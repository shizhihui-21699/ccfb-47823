package hump

import (
	"math"
	"sort"
)

// Sample is one point on a simulated roll profile: arc position s (m from
// crest), speed v (m/s) and elapsed time t (s since the cut's front crossed
// the crest).
type Sample struct {
	S float64 `json:"s"`
	V float64 `json:"v"`
	T float64 `json:"t"`
}

// Profile is the dense forward trajectory of one cut.
type Profile struct {
	StepM   float64   `json:"step_m"`
	Samples []Sample  `json:"samples"`
	EndS    float64   `json:"end_s"`
	EndV    float64   `json:"end_v"`
	EndT    float64   `json:"end_t"`
	MinV    float64   `json:"min_v"`
	Stopped bool      `json:"stopped"`
}

// TimeAt returns the time at which the cut's front reference reaches arc
// position s (linear interpolation; clamped to the profile ends).
func (p *Profile) TimeAt(s float64) float64 {
	if len(p.Samples) == 0 {
		return 0
	}
	if s <= p.Samples[0].S {
		return p.Samples[0].T
	}
	last := p.Samples[len(p.Samples)-1]
	if s >= last.S {
		return last.T
	}
	i := sort.Search(len(p.Samples)-1, func(i int) bool { return p.Samples[i+1].S >= s })
	a, b := p.Samples[i], p.Samples[i+1]
	if b.S == a.S {
		return a.T
	}
	f := (s - a.S) / (b.S - a.S)
	return a.T + f*(b.T-a.T)
}

// SpeedAt returns the speed at arc position s.
func (p *Profile) SpeedAt(s float64) float64 {
	if len(p.Samples) == 0 {
		return 0
	}
	if s <= p.Samples[0].S {
		return p.Samples[0].V
	}
	last := p.Samples[len(p.Samples)-1]
	if s >= last.S {
		return last.V
	}
	i := sort.Search(len(p.Samples)-1, func(i int) bool { return p.Samples[i+1].S >= s })
	a, b := p.Samples[i], p.Samples[i+1]
	if b.S == a.S {
		return a.V
	}
	f := (s - a.S) / (b.S - a.S)
	return a.V + f*(b.V-a.V)
}

// AccelAt returns the longitudinal acceleration (m/s^2) at speed v on sec
// for a cut commanded at retarder level (0 = released). Positive is forward
// acceleration. Grade is downhill-positive; resistance always opposes motion.
func AccelAt(v float64, sec *Section, cut *Cut, level, resistFactor float64) float64 {
	w := cut.UnitResistanceNperKN(v, resistFactor)
	if sec.RadiusM > 0 {
		w += 600.0 / sec.RadiusM // curve附加阻力, N/kN (600/R)
	}
	w += sec.ExtraW
	a := G*sec.Grade - G*w/1000.0
	if sec.Retarder != nil && level > 0 {
		a -= level * sec.Retarder.MaxDecelFor(cut)
	}
	return a
}

// rk4V advances v along arc distance h (signed) for dv/ds = a(v)/v.
func rk4V(v, h float64, f func(float64) float64) float64 {
	k1 := f(v)
	k2 := f(v + h*k1/2)
	k3 := f(v + h*k2/2)
	k4 := f(v + h*k3)
	return v + h*(k1+2*k2+2*k3+k4)/6
}

func speedDeriv(v float64, sec *Section, cut *Cut, level, factor float64) float64 {
	// Avoid singularity at a standstill; planning trajectories never approach it.
	vv := math.Max(v, 0.05)
	return AccelAt(vv, sec, cut, level, factor) / vv
}

// integrateSectionExit integrates one section forward and returns the exit
// speed. stepM controls the RK4 distance step.
func integrateSectionExit(sec Section, vIn, level, resistFactor, stepM float64, cut *Cut) float64 {
	L := sec.LengthM
	if L <= 0 {
		return vIn
	}
	n := int(math.Round(L / stepM))
	if n < 1 {
		n = 1
	}
	h := L / float64(n)
	v := vIn
	for i := 0; i < n; i++ {
		v = rk4V(v, h, func(x float64) float64 {
			return speedDeriv(x, &sec, cut, level, resistFactor)
		})
		if v <= 0.02 {
			return 0
		}
	}
	return v
}

// backwardSectionEntry integrates one section BACKWARD from a known exit
// speed vOut (with the given retarder level) and returns the entrance speed.
func backwardSectionEntry(sec Section, vOut, level, resistFactor, stepM float64, cut *Cut) float64 {
	L := sec.LengthM
	if L <= 0 {
		return vOut
	}
	n := int(math.Round(L / stepM))
	if n < 1 {
		n = 1
	}
	h := -L / float64(n) // negative distance step
	v := vOut
	for i := 0; i < n; i++ {
		v = rk4V(v, h, func(x float64) float64 {
			return speedDeriv(x, &sec, cut, level, resistFactor)
		})
	}
	return v
}

// BackwardRun integrates a contiguous run of FREE sections (no retarder
// braking; retarder sections must be handled via backwardSectionEntry with a
// level) backward from vEnd at the downstream boundary and returns the speed
// at the upstream boundary.
func BackwardRun(secs []Section, vEnd, resistFactor, stepM float64, cut *Cut) float64 {
	v := vEnd
	for i := len(secs) - 1; i >= 0; i-- {
		v = backwardSectionEntry(secs[i], v, 0, resistFactor, stepM, cut)
	}
	return v
}

// Simulate runs the full route forward, stopping at targetS (<= total
// section length; 0 means the end of the sections). levels maps retarder ID
// to continuous brake level; missing IDs are released.
func Simulate(secs []Section, v0 float64, cut *Cut, levels map[string]float64, opt Options, targetS float64) *Profile {
	step := opt.StepM
	p := &Profile{StepM: step, MinV: math.Inf(1)}
	v := v0
	t := 0.0
	s := 0.0
	p.Samples = append(p.Samples, Sample{S: 0, V: v, T: 0})

	for si := range secs {
		sec := secs[si]
		rem := sec.LengthM
		if targetS > 0 && s+rem > targetS {
			rem = math.Max(0, targetS-s)
		}
		if rem <= 1e-9 {
			break
		}
		level := 0.0
		if sec.Retarder != nil {
			level = levels[sec.Retarder.ID]
		}
		n := int(math.Round(rem / step))
		if n < 1 {
			n = 1
		}
		h := rem / float64(n)
		for i := 0; i < n; i++ {
			vOld := v
			v = rk4V(v, h, func(x float64) float64 {
				return speedDeriv(x, &sec, cut, level, opt.ResistanceFactor)
			})
			// Time increment via trapezoid on 1/v.
			vMid := math.Max(0.05, 0.5*(vOld+v))
			t += h / vMid
			s += h
			if v < p.MinV {
				p.MinV = v
			}
			p.Samples = append(p.Samples, Sample{S: s, V: v, T: t})
			if v <= 0.02 {
				p.Stopped = true
				p.EndS, p.EndV, p.EndT = s, 0, t
				return p
			}
		}
		if targetS > 0 && s >= targetS-1e-9 {
			break
		}
	}
	if math.IsInf(p.MinV, 1) {
		p.MinV = v
	}
	p.EndS, p.EndV, p.EndT = s, v, t
	return p
}

// ClipSections returns copies of secs whose total length is exactly targetS
// (the last touched section is truncated). If targetS >= total length the
// full slice is returned (copied).
func ClipSections(secs []Section, targetS float64) []Section {
	total := 0.0
	for _, s := range secs {
		total += s.LengthM
	}
	out := make([]Section, len(secs))
	copy(out, secs)
	if targetS <= 0 || targetS >= total-1e-9 {
		return out
	}
	acc := 0.0
	for i := range out {
		if acc+out[i].LengthM >= targetS-1e-9 {
			out[i].LengthM = math.Max(0, targetS-acc)
			return out[:i+1]
		}
		acc += out[i].LengthM
	}
	return out
}

// SolveRetarderLevel finds the continuous brake level in [0,1] that makes a
// retarder section exit at vTarget from vIn. It returns the level and false
// if vTarget is outside the achievable range [full-brake exit, released exit].
func SolveRetarderLevel(sec Section, vIn float64, vTarget float64, cut *Cut, opt Options) (float64, bool) {
	step := opt.StepM
	outFree := integrateSectionExit(sec, vIn, 0, opt.ResistanceFactor, step, cut)
	outFull := integrateSectionExit(sec, vIn, 1, opt.ResistanceFactor, step, cut)
	const eps = 1e-6
	if vTarget >= outFree-eps {
		return 0, true
	}
	if vTarget <= outFull+eps {
		return 1, true
	}
	lo, hi := 0.0, 1.0
	for i := 0; i < 48; i++ {
		mid := 0.5 * (lo + hi)
		out := integrateSectionExit(sec, vIn, mid, opt.ResistanceFactor, step, cut)
		if out > vTarget {
			lo = mid // too fast -> brake harder
		} else {
			hi = mid
		}
	}
	return 0.5 * (lo + hi), true
}

// BestDiscreteLevel picks the allowed discrete brake grade whose section
// exit speed is closest to targetExit from vIn.
func BestDiscreteLevel(sec Section, vIn, targetExit float64, cut *Cut, opt Options) float64 {
	levels := sec.Retarder.Levels
	if len(levels) == 0 {
		return Clampf(targetExit, 0, 1)
	}
	best := levels[0]
	bestErr := math.Inf(1)
	for _, l := range levels {
		out := integrateSectionExit(sec, vIn, l, opt.ResistanceFactor, opt.StepM, cut)
		if err := math.Abs(out - targetExit); err < bestErr {
			bestErr, best = err, l
		}
	}
	return best
}

// Clampf clamps x to [lo, hi].
func Clampf(x, lo, hi float64) float64 {
	if x < lo {
		return lo
	}
	if x > hi {
		return hi
	}
	return x
}

// RunExit integrates a chain of free (unbraked) sections forward from v0
// and returns the exit speed.
func RunExit(secs []Section, v0, resistFactor, stepM float64, cut *Cut) float64 {
	v := v0
	for i := range secs {
		v = integrateSectionExit(secs[i], v, 0, resistFactor, stepM, cut)
	}
	return v
}

// invertMonotone solves f(x)=y for a monotone non-decreasing f on [lo,hi]
// by bisection, clamping to the search bounds when y lies outside f's range.
func invertMonotone(f func(float64) float64, y, lo, hi float64) float64 {
	if y <= f(lo) {
		return lo
	}
	if y >= f(hi) {
		return hi
	}
	for i := 0; i < 48; i++ {
		m := 0.5 * (lo + hi)
		if f(m) < y {
			lo = m
		} else {
			hi = m
		}
	}
	return 0.5 * (lo + hi)
}

// FreeRunUpstreamWindow inverts a monotone forward free-run map. Given an
// acceptable downstream speed window [yLo,yHi] at the run's downstream end it
// returns the upstream speed window [xLo,xHi] whose forward images land in
// that window. Unlike naive backward integration it is well-defined for runs
// whose grade/resistance balance makes the inverse ill-conditioned at low
// speed (the lower bound collapses to the operating floor). ok is false when
// even the slowest considered upstream speed maps above yHi (geometry cannot
// satisfy the downstream window).
func FreeRunUpstreamWindow(secs []Section, yLo, yHi float64, cut *Cut, opt Options) (xLo, xHi float64, ok bool) {
	f := func(x float64) float64 {
		return RunExit(secs, x, opt.ResistanceFactor, opt.StepM, cut)
	}
	const xFloor = 0.3
	xHi = invertMonotone(f, yHi, xFloor, 25.0)
	fFloor := f(xFloor)
	if fFloor >= yLo {
		xLo = xFloor // lower target bound is non-binding
	} else {
		xLo = invertMonotone(f, yLo, xFloor, math.Max(xHi, xFloor+1e-6))
	}
	if fFloor > yHi+1e-6 {
		return xLo, xHi, false
	}
	return xLo, xHi, true
}

// MaxTurnoutSpeed returns the highest speed reached inside any turnout zone
// of a simulated run and the ID of the turnout attaining it.
func MaxTurnoutSpeed(secs []Section, prof *Profile) (float64, string) {
	var maxV float64
	maxID := ""
	s := 0.0
	for i := range secs {
		sec := secs[i]
		if sec.Turnout != nil {
			zoneMax := 0.0
			for _, smp := range prof.Samples {
				if smp.S >= s-1e-9 && smp.S <= s+sec.LengthM+1e-9 && smp.V > zoneMax {
					zoneMax = smp.V
				}
			}
			if zoneMax > maxV {
				maxV, maxID = zoneMax, sec.Turnout.ID
			}
		}
		s += sec.LengthM
	}
	return maxV, maxID
}

// Kmh converts m/s to km/h.
func Kmh(vMps float64) float64 { return vMps * 3.6 }
