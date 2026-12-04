// Package hump implements hump-yard rolling (驼峰溜放) speed planning.
//
// The service takes a classification plan (cuts with destination track,
// car types and loads) and computes, for every cut, the target exit speed
// at each retarder stage (各级减速器出口速度), together with brake levels,
// the predicted coupling speed at the standing consist and the switch
// headway margins at every routing turnout.
//
// All internal quantities are SI: metres, seconds, kilograms, newtons and
// metres/second. The JSON/CLI surface also reports km/h.
package hump

import "math"

// G is standard gravity in m/s^2.
const G = 9.81

// ---------- Plan input ----------

// Options tunes the planning model. Zero fields are replaced by DefaultOptions.
type Options struct {
	// CoupleTargetMps is the desired speed at contact with the standing
	// consist (安全连挂速度目标, ~3.2 km/h).
	CoupleTargetMps float64 `json:"couple_target_mps"`
	// CoupleMinMps / CoupleMaxMps bracket the acceptable coupling speed.
	CoupleMinMps float64 `json:"couple_min_mps"`
	CoupleMaxMps float64 `json:"couple_max_mps"`
	// SwitchMarginSec is the extra safety time added on top of the turnout
	// conversion time when checking cut-to-cut headways.
	SwitchMarginSec float64 `json:"switch_margin_sec"`
	// LaunchIntervalSec is the default time between consecutive cuts crossing
	// the hump crest (推峰/溜放间隔).
	LaunchIntervalSec float64 `json:"launch_interval_sec"`
	// LaunchGapsSec optionally gives the per-gap crest intervals; when present
	// its i-th entry is the gap between cut i and cut i+1.
	LaunchGapsSec []float64 `json:"launch_gaps_sec,omitempty"`
	// ResistanceFactor multiplies all rolling/curve/turnout resistance
	// (1.0 = dry rail nominal; ~1.1-1.25 for cold/wet/adverse conditions).
	ResistanceFactor float64 `json:"resistance_factor"`
	// StepM is the integration distance step.
	StepM float64 `json:"step_m"`
	// MinRollSpeedMps is the speed below which a cut is judged at risk of
	// stalling on the classification track (停半路).
	MinRollSpeedMps float64 `json:"min_roll_speed_mps"`
	// MaxAdjustIter bounds the headway-adjustment loop.
	MaxAdjustIter int `json:"max_adjust_iter"`
}

// DefaultOptions returns the planning parameters chosen for this service.
// They are engineering planning values (see README "参数取值") and are meant
// to be calibrated against the yard's own retarder and resistance measurements.
func DefaultOptions() Options {
	return Options{
		CoupleTargetMps:   0.90, // 3.24 km/h, gentle coupling
		CoupleMinMps:      0.55, // 1.98 km/h below which a stop is likely
		CoupleMaxMps:      1.35, // 4.86 km/h, hard safe-coupling ceiling ~5 km/h
		SwitchMarginSec:   1.0,  // conversion time plus 1 s safety margin
		LaunchIntervalSec: 26.0, // nominal crest release interval between cuts
		ResistanceFactor:  1.0,
		StepM:             0.5,
		MinRollSpeedMps:   0.30,
		MaxAdjustIter:     16,
	}
}

// WithDefaults fills zero/unset fields.
func (o Options) WithDefaults() Options {
	d := DefaultOptions()
	if o.CoupleTargetMps <= 0 {
		o.CoupleTargetMps = d.CoupleTargetMps
	}
	if o.CoupleMinMps <= 0 {
		o.CoupleMinMps = d.CoupleMinMps
	}
	if o.CoupleMaxMps <= 0 {
		o.CoupleMaxMps = d.CoupleMaxMps
	}
	if o.CoupleMaxMps <= o.CoupleTargetMps {
		o.CoupleMaxMps = d.CoupleMaxMps
	}
	if o.SwitchMarginSec <= 0 {
		o.SwitchMarginSec = d.SwitchMarginSec
	}
	if o.LaunchIntervalSec <= 0 {
		o.LaunchIntervalSec = d.LaunchIntervalSec
	}
	if o.ResistanceFactor <= 0 {
		o.ResistanceFactor = d.ResistanceFactor
	}
	if o.StepM <= 0 {
		o.StepM = d.StepM
	}
	if o.MinRollSpeedMps <= 0 {
		o.MinRollSpeedMps = d.MinRollSpeedMps
	}
	if o.MaxAdjustIter <= 0 {
		o.MaxAdjustIter = d.MaxAdjustIter
	}
	return o
}

// CarInput is one homogeneous group of cars in a cut. A cut may contain
// several groups (mixed types/loads). Count defaults to 1. Optional pointer
// overrides replace the CarTypeDB nominal values.
type CarInput struct {
	Type    string   `json:"type"`              // C70 / C64 / P70 / G70 / N17 ...
	State   string   `json:"state"`             // "loaded" (default) or "empty"
	Count   int      `json:"count"`             // number of identical cars
	LoadKg  *float64 `json:"load_kg,omitempty"` // per-car payload override
	TareKg  *float64 `json:"tare_kg,omitempty"` // per-car tare override
	LengthM *float64 `json:"length_m,omitempty"`
	Axles   *int     `json:"axles,omitempty"`
	CdA     *float64 `json:"cda_m2,omitempty"` // aerodynamic drag area per car
}

// CutInput is one 车组 from the classification plan.
type CutInput struct {
	ID            string      `json:"id"`
	TrackID       string      `json:"track_id"`
	Cars          []CarInput  `json:"cars"`
	CrestSpeedMps *float64    `json:"crest_speed_mps,omitempty"`
}

// PlanRequest is the service request body.
type PlanRequest struct {
	Options Options    `json:"options"`
	Cuts    []CutInput `json:"cuts"`
}

// ---------- Resolved domain model ----------

// Car is one resolved car (all physical parameters in SI).
type Car struct {
	Type   string  `json:"type"`
	State  string  `json:"state"` // loaded | empty
	TareKg float64 `json:"tare_kg"`
	LoadKg float64 `json:"load_kg"`
	LengthM float64 `json:"length_m"`
	Axles  int     `json:"axles"`
	CdA    float64 `json:"cda_m2"`

	// Rolling-resistance formula w0(v_kmh) = A + B*v + C*v^2, unit N/kN.
	W0A float64
	W0B float64
	W0C float64
}

// MassKg is the total in-train mass of the car (tare + payload).
func (c Car) MassKg() float64 { return c.TareKg + c.LoadKg }

// Cut is a resolved 车组: one or more coupled cars that roll as one body.
type Cut struct {
	ID            string
	TrackID       string
	Cars          []Car
	MassKg        float64
	LengthM       float64
	Axles         int
	CrestSpeedMps float64
}

// CarCount returns the number of cars.
func (c *Cut) CarCount() int { return len(c.Cars) }

// Summary is a human-readable description, e.g. "12×C70 loaded + 2×P70 empty".
func (c *Cut) Summary() string {
	type key struct{ t, s string }
	counts := map[key]int{}
	for _, car := range c.Cars {
		counts[key{car.Type, car.State}]++
	}
	// stable order via the first appearance of each key
	seen := map[key]bool{}
	var out string
	for _, car := range c.Cars {
		k := key{car.Type, car.State}
		if seen[k] {
			continue
		}
		seen[k] = true
		n := counts[k]
		state := "loaded"
		if car.State == "empty" {
			state = "empty"
		}
		if out != "" {
			out += " + "
		}
		out += formatCount(n) + "×" + car.Type + " " + state
	}
	return out
}

func formatCount(n int) string {
	if n <= 1 {
		return "1"
	}
	return itoa(n)
}

func itoa(n int) string {
	if n == 0 {
		return "0"
	}
	var b [20]byte
	i := len(b)
	for n > 0 {
		i--
		b[i] = byte('0' + n%10)
		n /= 10
	}
	return string(b[i:])
}

// UnitResistanceNperKN returns the cut's equivalent unit running resistance
// at speed vMps, in N per kN of total weight. It blends the per-car
// speed-dependent basic resistance weighted by car weight and adds the
// aerodynamic drag converted to the same unit. factor scales the result
// (rail/weather condition factor).
func (c *Cut) UnitResistanceNperKN(vMps, factor float64) float64 {
	vKmh := vMps * 3.6
	var weighted, weightKN float64
	var cdA float64
	for i := range c.Cars {
		car := &c.Cars[i]
		wKN := car.MassKg() * G / 1000.0
		w0 := car.W0A + car.W0B*vKmh + car.W0C*vKmh*vKmh
		weighted += w0 * wKN
		weightKN += wKN
		cdA += car.CdA
	}
	wUnit := 0.0
	if weightKN > 0 {
		wUnit = weighted / weightKN
	}
	// Aerodynamic drag: F = 0.5 * rho * CdA * v^2 (rho = 1.225 kg/m^3).
	fAero := 0.5 * 1.225 * cdA * vMps * vMps
	wUnit += fAero / weightKN // N per kN of weight
	return wUnit * factor
}

// ---------- Yard topology ----------

// Retarder is a 减速器 braking stage. Two authority models are supported:
//
//   - ConstantForcePerAxleN > 0: each wheelset on the retarder receives a
//     level-scaled brake force. The resulting deceleration depends on the
//     cut's mass and axle count, so empty cuts get much stronger deceleration
//     at the same level than loaded cuts (and the planner must choose lower
//     levels for them).
//   - otherwise MaxDecelMps2 is used as the level-1 equivalent deceleration
//     (load-compensated / gravity-type behaviour).
//
// Levels are the discrete brake settings the field controller can command
// (0 = released). The planner first solves a continuous level and then maps
// it to the nearest discrete level for the advisory setting.
type Retarder struct {
	ID                 string    `json:"id"`
	Name               string    `json:"name"`
	Stage              int       `json:"stage"` // 1 = 间隔制动位(一部位), 2 = 目的制动位(二部位)
	ForcePerAxleN      float64   `json:"force_per_axle_n,omitempty"`
	MaxDecelMps2       float64   `json:"max_decel_mps2"`
	MaxDecelCapMps2    float64   `json:"max_decel_cap_mps2,omitempty"`
	Levels             []float64 `json:"levels"`
}

// MaxDecelFor returns the full-brake deceleration authority for a cut.
func (r *Retarder) MaxDecelFor(cut *Cut) float64 {
	if r.ForcePerAxleN > 0 && cut.MassKg > 0 && cut.Axles > 0 {
		a := r.ForcePerAxleN * float64(cut.Axles) / cut.MassKg
		if r.MaxDecelCapMps2 > 0 && a > r.MaxDecelCapMps2 {
			a = r.MaxDecelCapMps2
		}
		return a
	}
	return r.MaxDecelMps2
}

// NearestLevel maps a continuous [0,1] level to the closest allowed discrete
// level.
func (r *Retarder) NearestLevel(level float64) float64 {
	if len(r.Levels) == 0 {
		return math.Max(0, math.Min(1, level))
	}
	best := r.Levels[0]
	bestD := math.Abs(level - best)
	for _, l := range r.Levels[1:] {
		if d := math.Abs(level - l); d < bestD {
			best, bestD = l, d
		}
	}
	return best
}

// Turnout is a 分路道岔 with its conversion time and controlled passage
// speed limit (lateral/diverging speed through the switch zone).
type Turnout struct {
	ID            string  `json:"id"`
	Name          string  `json:"name"`
	ConvertSec    float64 `json:"convert_sec"`     // 道岔转换(扳动)时间
	SpeedLimitMps float64 `json:"speed_limit_mps"` // max speed through the switch zone (0 = no limit)
}

// Section is one homogeneous piece of route geometry. Length is metres;
// Grade is the downhill gradient as a fraction (0.04 = 40‰ downhill);
// RadiusM is curve radius (0 = tangent); ExtraW is added unit resistance
// in N/kN (turnout crossing resistance etc.).
type Section struct {
	ID       string    `json:"id"`
	Kind     string    `json:"kind"` // approach | grade | retarder | turnout | curve | track
	LengthM  float64   `json:"length_m"`
	Grade    float64   `json:"grade"`
	RadiusM  float64   `json:"radius_m"`
	ExtraW   float64   `json:"extra_w"`
	Retarder *Retarder `json:"retarder,omitempty"`
	Turnout  *Turnout  `json:"turnout,omitempty"`
	Branch   string    `json:"branch,omitempty"`
}

// TurnoutPass records a turnout crossed by a route and its absolute arc
// coordinates (from the crest, s=0 at the crest).
type TurnoutPass struct {
	TurnoutID string  `json:"turnout_id"`
	Branch    string  `json:"branch"` // route position through the switch: "straight" or branch id
	StartS    float64 `json:"start_s"`
	EndS      float64 `json:"end_s"`
}

// RetarderPass records a retarder stage on a route.
type RetarderPass struct {
	RetarderID   string  `json:"retarder_id"`
	Stage        int     `json:"stage"`
	SectionIndex int     `json:"section_index"`
	StartS       float64 `json:"start_s"`
	EndS         float64 `json:"end_s"`
}

// Route is the ordered section list from the hump crest to the buffer end of
// one classification track.
type Route struct {
	TrackID    string          `json:"track_id"`
	Sections   []Section       `json:"sections"`
	Passes     []TurnoutPass   `json:"passes"`
	Retarders  []RetarderPass  `json:"retarders"`
	BufferS    float64         `json:"buffer_s"`
}

// Track is a classification (调车) track. InitialStandingM is the length of
// the parked consist already standing at the buffer before the plan is run.
type Track struct {
	ID               string  `json:"id"`
	Name             string  `json:"name"`
	LengthM          float64 `json:"length_m"`
	InitialStandingM float64 `json:"initial_standing_m"`
}

// Yard is the complete hump-yard topology used by the planner.
type Yard struct {
	Name          string              `json:"name"`
	CrestSpeedMps float64             `json:"crest_speed_mps"`
	Tracks        map[string]*Track   `json:"tracks"`
	Routes        map[string]*Route   `json:"routes"`
	Turnouts      map[string]*Turnout `json:"turnouts"`
	Retarders     map[string]*Retarder `json:"retarders"`
}

// ---------- Result DTOs ----------

// StageResult is the computed setpoint for one retarder on one cut.
type StageResult struct {
	RetarderID         string  `json:"retarder_id"`
	Stage              int     `json:"stage"`
	Name               string  `json:"name"`
	EntrySpeedMps      float64 `json:"entry_speed_mps"`
	ExitSpeedMps       float64 `json:"exit_speed_mps"`
	ExitSpeedKmh       float64 `json:"exit_speed_kmh"`
	BrakeLevel         float64 `json:"brake_level"`
	BrakeLevelDiscrete float64 `json:"brake_level_discrete"`
	MaxDecelMps2       float64 `json:"max_decel_mps2"`
	FullBrakeExitMps   float64 `json:"full_brake_exit_mps"`
	ReleasedExitMps    float64 `json:"released_exit_mps"`
}

// Adjustment records a headway-driven change of a cut's first-stage setpoint.
type Adjustment struct {
	Iteration     int     `json:"iteration"`
	CutID         string  `json:"cut_id"`
	TurnoutID     string  `json:"turnout_id"`
	StageRetarder string  `json:"stage_retarder"`
	FromExitMps   float64 `json:"from_exit_mps"`
	ToExitMps     float64 `json:"to_exit_mps"`
	Reason        string  `json:"reason"`
}

// CutResult is the full planning result for one cut.
type CutResult struct {
	CutID              string       `json:"cut_id"`
	TrackID            string       `json:"track_id"`
	CarsSummary       string       `json:"cars_summary"`
	CarCount          int          `json:"car_count"`
	MassT              float64      `json:"mass_t"`
	LengthM            float64      `json:"length_m"`
	StandingBeforeM    float64      `json:"standing_before_m"`
	TargetS            float64      `json:"target_s"`
	TargetCoupleMps    float64      `json:"target_couple_mps"`
	Stages             []StageResult `json:"stages"`
	CoupleSpeedMps     float64      `json:"couple_speed_mps"`
	CoupleSpeedKmh     float64      `json:"couple_speed_kmh"`
	DiscreteCoupleMps  float64      `json:"discrete_couple_mps"`
	TravelSec          float64      `json:"travel_sec"`
	MinSpeedMps        float64      `json:"min_speed_mps"`
	BrakeEnergyKJ      float64      `json:"brake_energy_kj"`
	Feasible           bool         `json:"feasible"`
	Warnings           []string     `json:"warnings"`
	Adjustments        []Adjustment `json:"adjustments,omitempty"`
}

// HeadwayCheck is the timing check for one consecutive cut pair at one
// turnout where the routes require different switch positions.
type HeadwayCheck struct {
	PairIndex        int     `json:"pair_index"`
	CutA             string  `json:"cut_a"`
	CutB             string  `json:"cut_b"`
	PairIndexA       int     `json:"pair_index_a"`
	PairIndexB       int     `json:"pair_index_b"`
	TurnoutID        string  `json:"turnout_id"`
	BranchA          string  `json:"branch_a"`
	BranchB          string  `json:"branch_b"`
	ConversionReqSec float64 `json:"conversion_req_sec"`
	ActualGapSec     float64 `json:"actual_gap_sec"`
	MarginSec        float64 `json:"margin_sec"`
	OK               bool    `json:"ok"`
}

// Conflict is a plan-level problem the service could not resolve by speed
// control alone.
type Conflict struct {
	Type                       string  `json:"type"` // headway | feasibility
	Message                    string  `json:"message"`
	CutID                      string  `json:"cut_id,omitempty"`
	TurnoutID                  string  `json:"turnout_id,omitempty"`
	DeficitSec                 float64 `json:"deficit_sec,omitempty"`
	SuggestedLaunchIntervalSec float64 `json:"suggested_launch_interval_sec,omitempty"`
}

// KPI is the whole-plan efficiency/quality summary.
type KPI struct {
	Cuts                  int     `json:"cuts"`
	FeasibleCuts          int     `json:"feasible_cuts"`
	HeadwayChecks         int     `json:"headway_checks"`
	Violations            int     `json:"violations"`
	Adjustments            int     `json:"adjustments"`
	MaxCoupleKmh          float64 `json:"max_couple_kmh"`
	MinCoupleKmh          float64 `json:"min_couple_kmh"`
	MinHeadwayMarginSec   float64 `json:"min_headway_margin_sec"`
	TotalBrakeEnergyMJ    float64 `json:"total_brake_energy_mj"`
	TotalRollTimeSec      float64 `json:"total_roll_time_sec"`
	MeanFirstExitKmh      float64 `json:"mean_first_exit_kmh"`
}

// PlanResponse is the service result.
type PlanResponse struct {
	YardName   string         `json:"yard_name"`
	Options    Options        `json:"options"`
	Cuts       []CutResult    `json:"cuts"`
	Headways   []HeadwayCheck `json:"headways"`
	Adjustments []Adjustment  `json:"adjustments"`
	Conflicts  []Conflict     `json:"conflicts"`
	KPI        KPI            `json:"kpi"`
}
