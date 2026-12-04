package hump

import (
	"fmt"
	"math"
)

// Service is the speed-planning service. Compute is read-only on the Yard and
// the service is safe for concurrent use once the Yard is built.
type Service struct {
	Yard *Yard
}

// NewService creates a service over y; a nil yard selects DefaultYard.
func NewService(y *Yard) *Service {
	if y == nil {
		y = DefaultYard()
	}
	return &Service{Yard: y}
}

// Compute resolves the plan, plans every cut against the evolving track
// occupancy, runs switch-headway checks and resolves conversion conflicts by
// directly solving the trailing cut's first-stage exit speed.
func (s *Service) Compute(req PlanRequest) (*PlanResponse, error) {
	if len(req.Cuts) == 0 {
		return nil, fmt.Errorf("plan contains no cuts")
	}
	opt := req.Options.WithDefaults()

	cuts := make([]*Cut, len(req.Cuts))
	seenIDs := map[string]bool{}
	for i, in := range req.Cuts {
		if in.ID == "" {
			in.ID = fmt.Sprintf("C%02d", i+1)
		}
		if seenIDs[in.ID] {
			return nil, fmt.Errorf("duplicate cut id %q", in.ID)
		}
		seenIDs[in.ID] = true
		cut, err := ResolveCut(in)
		if err != nil {
			return nil, err
		}
		if _, ok := s.Yard.Routes[cut.TrackID]; !ok {
			return nil, fmt.Errorf("cut %q: unknown destination track %q (yard has %v)",
				cut.ID, cut.TrackID, trackIDs(s.Yard))
		}
		cuts[i] = cut
	}

	n := len(cuts)

	// Contact-point standing length for each cut in plan order: initial
	// parked consist plus the lengths of earlier cuts routed to the same track.
	standBefore := make([]float64, n)
	occ := make(map[string]float64, len(s.Yard.Tracks))
	for id, t := range s.Yard.Tracks {
		occ[id] = t.InitialStandingM
	}
	for i, c := range cuts {
		standBefore[i] = occ[c.TrackID]
		occ[c.TrackID] += c.LengthM
	}

	forced := map[int]float64{} // cut index -> pinned first-stage exit m/s
	adjustments := []Adjustment{}
	var plans []*PlannedCut
	checks := []HeadwayCheck{}
	conflicts := []Conflict{}

	for iter := 0; iter < opt.MaxAdjustIter; iter++ {
		plans = make([]*PlannedCut, n)
		for i, c := range cuts {
			var f *float64
			if v, ok := forced[i]; ok {
				vv := v
				f = &vv
			}
			plans[i] = PlanCut(s.Yard, c, standBefore[i], opt, f)
		}

		checks = CheckHeadways(s.Yard, plans, opt)
		bad := Violations(checks)
		if len(bad) == 0 {
			break
		}

		worst := WorstViolation(bad)
		ai, bi := worst.PairIndexA, worst.PairIndexB
		passA := passFor(plans[ai].Route, worst.TurnoutID)
		passB := passFor(plans[bi].Route, worst.TurnoutID)
		launches := LaunchTimes(n, opt)
		reqGap := s.Yard.Turnouts[worst.TurnoutID].ConvertSec + opt.SwitchMarginSec

		// Trailing cut B's front must reach the switch-zone upstream edge no
		// earlier than (A's tail clears the downstream edge) + conversion +
		// margin. Work in B-relative crest time:
		//   launchB + TimeB(passB.Start) >= launchA + TimeA(passA.End + L_A) + reqGap
		tClearA := plans[ai].Profile.TimeAt(passA.EndS + cuts[ai].LengthM)
		needTimeB := launches[ai]-launches[bi] + tClearA + reqGap + 0.5 // operational cushion

		pcB := plans[bi]
		cur := pcB.Result.Stages[0].ExitSpeedMps
		floor := pcB.FirstFloorMps
		if fb := pcB.Result.Stages[0].FullBrakeExitMps; fb > floor {
			floor = fb // cannot command an exit below the full-brake reach
		}
		floor = math.Min(floor, cur)

		// Lightweight (no discrete advisory) full continuous plan for a
		// candidate pinned R1 exit: it carries the verified profile and the
		// downstream coupling feasibility verdict.
		eval := func(e0 float64) *PlannedCut {
			e := e0
			return planCut(s.Yard, cuts[bi], standBefore[bi], opt, &e, false)
		}
		arrivalOf := func(pc *PlannedCut) float64 { return pc.Profile.TimeAt(passB.StartS) }

		pcFloor := eval(floor)
		if arrivalOf(pcFloor) < needTimeB {
			// Even maximum interval braking cannot create the required gap:
			// speed control alone is insufficient for this sequencing/schedule.
			escalateHeadway(bad, worst, opt, plans, opt.LaunchIntervalSec+
				math.Max(0, worst.ConversionReqSec-worst.ActualGapSec), &conflicts)
			break
		}

		// Bisect the highest R1 exit whose switch arrival is late enough
		// (lower exit -> later arrival). Minimal intervention wins.
		okE, badE := floor, cur
		for k := 0; k < 20; k++ {
			mid := 0.5 * (okE + badE)
			if arrivalOf(eval(mid)) >= needTimeB {
				okE = mid
			} else {
				badE = mid
			}
		}
		eStar := round3(okE)
		pcStar := eval(eStar)
		if !pcStar.Result.Feasible {
			// The delay required at the switch would push the cut below the
			// speed envelope needed to reach its coupling target: the schedule
			// or sequence, not the retarder setpoints, is the problem.
			escalateHeadway(bad, worst, opt, plans, opt.LaunchIntervalSec+
				math.Max(0, worst.ConversionReqSec-worst.ActualGapSec), &conflicts)
			break
		}
		if cur-eStar < 0.05 {
			eStar = round3(math.Max(floor, cur-0.15))
		}
		forced[bi] = eStar
		adjustments = append(adjustments, Adjustment{
			Iteration:     iter + 1,
			CutID:         cuts[bi].ID,
			TurnoutID:     worst.TurnoutID,
			StageRetarder: pcB.Result.Stages[0].RetarderID,
			FromExitMps:   cur,
			ToExitMps:     eStar,
			Reason: fmt.Sprintf("道岔 %s 转换间隔不足: 间隔 %.1fs < 要求 %.1fs (裕量 %.1fs)；反解后行车组 %s 一部位出口速度至 %.2f m/s (%.1f km/h)，且连挂方案仍可行",
				worst.TurnoutID, worst.ActualGapSec, worst.ConversionReqSec, worst.MarginSec,
				cuts[bi].ID, eStar, Kmh(eStar)),
		})
	}

	// If the iteration cap was reached with violations still open, report them.
	if len(checks) > 0 && len(Violations(checks)) > 0 && len(conflicts) == 0 {
		for _, ch := range Violations(checks) {
			conflicts = append(conflicts, headwayConflict(ch, opt, plans))
		}
	}

	// Per-cut feasibility conflicts.
	for i, pc := range plans {
		if !pc.Result.Feasible {
			msg := "速度方案不可行"
			if len(pc.Result.Warnings) > 0 {
				msg = pc.Result.Warnings[0]
			}
			conflicts = append(conflicts, Conflict{
				Type:    "feasibility",
				Message: msg,
				CutID:   cuts[i].ID,
			})
		}
	}

	if checks == nil {
		checks = []HeadwayCheck{}
	}
	resp := &PlanResponse{
		YardName:    s.Yard.Name,
		Options:     opt,
		Headways:    checks,
		Adjustments: adjustments,
		Conflicts:   conflicts,
		Cuts:        make([]CutResult, len(plans)),
	}

	adjByCut := map[string][]Adjustment{}
	for _, a := range adjustments {
		adjByCut[a.CutID] = append(adjByCut[a.CutID], a)
	}

	kpi := KPI{Cuts: n, MinHeadwayMarginSec: math.Inf(1)}
	var coupleVals, firstExits []float64
	for i, pc := range plans {
		cr := pc.Result
		if len(adjByCut[cr.CutID]) > 0 {
			cr.Adjustments = adjByCut[cr.CutID]
		}
		resp.Cuts[i] = cr

		if cr.Feasible {
			kpi.FeasibleCuts++
		}
		coupleVals = append(coupleVals, cr.CoupleSpeedKmh)
		if len(cr.Stages) > 0 {
			firstExits = append(firstExits, cr.Stages[0].ExitSpeedKmh)
		}
		kpi.TotalBrakeEnergyMJ += cr.BrakeEnergyKJ / 1000.0
		kpi.TotalRollTimeSec += cr.TravelSec
	}
	for _, h := range checks {
		if h.MarginSec < kpi.MinHeadwayMarginSec {
			kpi.MinHeadwayMarginSec = h.MarginSec
		}
	}
	kpi.HeadwayChecks = len(checks)
	kpi.Violations = len(Violations(checks))
	kpi.Adjustments = len(adjustments)
	if len(coupleVals) > 0 {
		kpi.MaxCoupleKmh = round2(maxFloat(coupleVals))
		kpi.MinCoupleKmh = round2(minFloat(coupleVals))
	}
	if len(firstExits) > 0 {
		kpi.MeanFirstExitKmh = round2(meanFloat(firstExits))
	}
	if math.IsInf(kpi.MinHeadwayMarginSec, 1) {
		kpi.MinHeadwayMarginSec = 0
	} else {
		kpi.MinHeadwayMarginSec = round2(kpi.MinHeadwayMarginSec)
	}
	kpi.TotalBrakeEnergyMJ = round2(kpi.TotalBrakeEnergyMJ)
	kpi.TotalRollTimeSec = round1(kpi.TotalRollTimeSec)
	resp.KPI = kpi
	return resp, nil
}

// escalateHeadway appends conflicts for the worst unresolved check (with a
// suggested crest interval) and for every other failing check.
func escalateHeadway(bad []HeadwayCheck, worst *HeadwayCheck, opt Options, plans []*PlannedCut, suggestedGap float64, conflicts *[]Conflict) {
	wc := headwayConflict(*worst, opt, plans)
	wc.SuggestedLaunchIntervalSec = round1(suggestedGap)
	*conflicts = append(*conflicts, wc)
	for _, ch := range bad {
		if ch.PairIndex == worst.PairIndex && ch.TurnoutID == worst.TurnoutID {
			continue
		}
		*conflicts = append(*conflicts, headwayConflict(ch, opt, plans))
	}
}

func passFor(r *Route, turnoutID string) TurnoutPass {
	for _, p := range r.Passes {
		if p.TurnoutID == turnoutID {
			return p
		}
	}
	return TurnoutPass{}
}

func headwayConflict(ch HeadwayCheck, opt Options, plans []*PlannedCut) Conflict {
	return Conflict{
		Type:      "headway",
		Message:   fmt.Sprintf("车组 %s 与 %s 在道岔 %s 的转换间隔不足: 实际 %.1fs, 要求 %.1fs", ch.CutA, ch.CutB, ch.TurnoutID, ch.ActualGapSec, ch.ConversionReqSec),
		CutID:     ch.CutB,
		TurnoutID: ch.TurnoutID,
		DeficitSec: func() float64 {
			d := ch.ConversionReqSec - ch.ActualGapSec
			if d < 0 {
				return 0
			}
			return round2(d)
		}(),
	}
}

func trackIDs(y *Yard) []string {
	ids := make([]string, 0, len(y.Tracks))
	for id := range y.Tracks {
		ids = append(ids, id)
	}
	for i := 0; i < len(ids); i++ {
		for j := i + 1; j < len(ids); j++ {
			if ids[j] < ids[i] {
				ids[i], ids[j] = ids[j], ids[i]
			}
		}
	}
	return ids
}

func maxFloat(xs []float64) float64 {
	m := xs[0]
	for _, x := range xs[1:] {
		if x > m {
			m = x
		}
	}
	return m
}

func minFloat(xs []float64) float64 {
	m := xs[0]
	for _, x := range xs[1:] {
		if x < m {
			m = x
		}
	}
	return m
}

func meanFloat(xs []float64) float64 {
	var s float64
	for _, x := range xs {
		s += x
	}
	return s / float64(len(xs))
}
