package hump

import (
	"fmt"
	"math"
)

// PlannedCut bundles the public result with the simulated profile needed by
// the headway checker.
type PlannedCut struct {
	Result          CutResult
	Cut             *Cut
	Route           *Route
	Profile         *Profile
	DiscreteProfile *Profile
	// First-stage (interval retarder) exit window propagated from the target.
	FirstFloorMps float64
	FirstCeilMps  float64
}

type speedWindow struct{ Lo, Hi float64 }

// PlanCut computes the retarder exit setpoints for one resolved cut against
// the given standing-consist length at its destination track, including the
// discrete-grade advisory search. See planCut for the full algorithm.
func PlanCut(yard *Yard, cut *Cut, standingM float64, opt Options, forcedFirstExit *float64) *PlannedCut {
	return planCut(yard, cut, standingM, opt, forcedFirstExit, true)
}

// planCut is the implementation. When advisory is false the discrete
// brake-grade combination search is skipped (the continuous profile and
// feasibility verdict are still computed), which keeps the headway search
// fast.
func planCut(yard *Yard, cut *Cut, standingM float64, opt Options, forcedFirstExit *float64, advisory bool) *PlannedCut {
	out := &PlannedCut{Cut: cut}
	res := CutResult{
		CutID:           cut.ID,
		TrackID:         cut.TrackID,
		CarsSummary:     cut.Summary(),
		CarCount:        cut.CarCount(),
		MassT:           cut.MassKg / 1000.0,
		LengthM:         cut.LengthM,
		StandingBeforeM: standingM,
		TargetCoupleMps: opt.CoupleTargetMps,
		Warnings:        []string{},
		Stages:          []StageResult{},
	}
	out.Result = res

	route, ok := yard.Routes[cut.TrackID]
	if !ok {
		res.Feasible = false
		res.Warnings = append(res.Warnings, fmt.Sprintf("yard has no route to track %q", cut.TrackID))
		out.Result = res
		return out
	}
	out.Route = route

	targetS := route.BufferS - standingM
	lastR := route.Retarders[len(route.Retarders)-1]
	if standingM > yard.Tracks[cut.TrackID].LengthM-15 || targetS < lastR.EndS+10 {
		res.Feasible = false
		res.TargetS = targetS
		res.Warnings = append(res.Warnings, fmt.Sprintf(
			"股道 %s 停留车长度 %.0f m 接近股道全长 %.0f m，目标连挂点越过目的减速器，需先清理股道",
			cut.TrackID, standingM, yard.Tracks[cut.TrackID].LengthM))
		out.Result = res
		return out
	}
	res.TargetS = targetS

	secs := ClipSections(route.Sections, targetS)

	rIdx := make([]int, 0, len(secs))
	for i := range secs {
		if secs[i].Retarder != nil {
			rIdx = append(rIdx, i)
		}
	}
	if len(rIdx) == 0 {
		res.Feasible = false
		res.Warnings = append(res.Warnings, "route contains no retarder stage")
		out.Result = res
		return out
	}
	nR := len(rIdx)

	v0 := cut.CrestSpeedMps
	if v0 <= 0 {
		v0 = yard.CrestSpeedMps
	}
	factor := opt.ResistanceFactor
	step := opt.StepM

	// ---- Backward pass: exit windows E[j] and entrance windows I[j] ----
	E := make([]speedWindow, nR)
	I := make([]speedWindow, nR)
	chainOK := true
	for j := nR - 1; j >= 0; j-- {
		ri := rIdx[j]
		var downstreamLo, downstreamHi float64
		if j == nR-1 {
			downstreamLo, downstreamHi = opt.CoupleMinMps, opt.CoupleMaxMps
		} else {
			downstreamLo, downstreamHi = I[j+1].Lo, I[j+1].Hi
		}
		run := secs[ri+1:]
		if j < nR-1 {
			run = secs[ri+1 : rIdx[j+1]] // free run into next retarder entrance
		}
		xLo, xHi, okWin := FreeRunUpstreamWindow(run, downstreamLo, downstreamHi, cut, opt)
		E[j] = speedWindow{Lo: xLo, Hi: xHi}
		if !okWin {
			chainOK = false
			res.Warnings = append(res.Warnings, fmt.Sprintf(
				"减速器 %s 下游风窗 [%.2f, %.2f] m/s 无法由上游自由溜放满足(坡度/阻力不匹配)",
				secs[ri].Retarder.ID, downstreamLo, downstreamHi))
		}
		// Entrance speeds that can reach E[j] with brake level in [0,1].
		Esec := secs[ri]
		I[j].Lo = math.Max(0.05, backwardSectionEntry(Esec, E[j].Lo, 0, factor, step, cut))
		I[j].Hi = backwardSectionEntry(Esec, E[j].Hi, 1, factor, step, cut)
		if I[j].Hi < I[j].Lo {
			I[j].Hi = I[j].Lo
		}
	}
	eLastIdeal := BackwardRun(secs[rIdx[nR-1]+1:], opt.CoupleTargetMps, factor, step, cut)
	if eLastIdeal <= 0 || math.IsNaN(eLastIdeal) {
		chainOK = false
		res.Warnings = append(res.Warnings, "目的减速器出口目标反推失败，检查末段坡度/阻力参数")
		eLastIdeal = opt.CoupleTargetMps + 1.0
	}

	// ---- Turnout passage speed ceiling tightens the first-stage exit window ----
	// All switch zones lie in the free run immediately downstream of R1
	// (before the next retarder in the modelled yard). Find the highest R1
	// exit speed that keeps every turnout zone at or below its speed limit.
	if lim := turnoutCeiling(secs, rIdx, cut, opt); lim > 0 && lim < E[0].Hi {
		E[0].Hi = lim
	}
	out.FirstFloorMps = E[0].Lo
	out.FirstCeilMps = E[0].Hi

	// ---- Forward pass: choose exit setpoints and solve brake levels ----
	levels := map[string]float64{}
	stageR := make([]*Retarder, 0, nR)
	v := v0
	feasible := chainOK
	var brakeEnergyKJ float64

	for i := 0; i < len(secs); i++ {
		sec := secs[i]
		if sec.Retarder == nil {
			v = integrateSectionExit(sec, v, 0, factor, step, cut)
			if v <= 0.02 {
				feasible = false
				res.Warnings = append(res.Warnings, fmt.Sprintf("车组 %s 在区段 %s 速度归零(溜放途中停车)", cut.ID, sec.ID))
			}
			continue
		}

		j := indexOfRetarder(rIdx, i)
		r := sec.Retarder
		stageR = append(stageR, r)
		vIn := v
		aMax := r.MaxDecelFor(cut)
		outFree := integrateSectionExit(sec, vIn, 0, factor, step, cut)
		outFull := integrateSectionExit(sec, vIn, 1, factor, step, cut)

		low := math.Max(E[j].Lo, outFull)
		high := math.Min(E[j].Hi, outFree)

		var eWant float64
		switch {
		case j == nR-1:
			// Last (destination) stage: target the exact coupling speed.
			eWant = Clampf(eLastIdeal, low, high)
			if eLastIdeal < low-0.05 || eLastIdeal > high+0.05 {
				feasible = false
				res.Warnings = append(res.Warnings, fmt.Sprintf(
					"目的减速器 %s 能力不足: 理想出口 %.2f m/s, 实际可达 [%.2f, %.2f] m/s (入口 %.2f)",
					r.ID, eLastIdeal, outFull, outFree, vIn))
			}
		case j == 0 && forcedFirstExit != nil:
			eWant = Clampf(*forcedFirstExit, low, high)
			if *forcedFirstExit < low-0.05 || *forcedFirstExit > high+0.05 {
				res.Warnings = append(res.Warnings, fmt.Sprintf(
					"间隔减速器 %s 调整目标 %.2f m/s 超出可达风窗 [%.2f, %.2f]，已限幅",
					r.ID, *forcedFirstExit, low, high))
			}
		default:
			if high < low-1e-6 {
				feasible = false
				eWant = high // best achievable attempt; the cut is flagged infeasible
				res.Warnings = append(res.Warnings, fmt.Sprintf(
					"减速器 %s 无前向可行出口风窗 (窗口[%.2f,%.2f], 可达[%.2f,%.2f])",
					r.ID, E[j].Lo, E[j].Hi, outFull, outFree))
			} else {
				// Efficiency rule: highest feasible exit = least braking that
				// still keeps the downstream chain and switch limits on target.
				eWant = high
			}
		}

		level, ok := SolveRetarderLevel(sec, vIn, eWant, cut, opt)
		if !ok {
			feasible = false
		}
		levels[r.ID] = level
		vOut := integrateSectionExit(sec, vIn, level, factor, step, cut)
		v = vOut
		// Recommended field grade is the allowed grade nearest the solved
		// continuous level for THIS stage/setpoint (keeps headway adjustments
		// consistent). End-to-end grade-combo verification is done below.
		disc := r.NearestLevel(level)

		brakeEnergyKJ += cut.MassKg * level * aMax * sec.LengthM / 1000.0

		res.Stages = append(res.Stages, StageResult{
			RetarderID:         r.ID,
			Stage:              r.Stage,
			Name:               r.Name,
			EntrySpeedMps:      round3(vIn),
			ExitSpeedMps:       round3(vOut),
			ExitSpeedKmh:       round2(Kmh(vOut)),
			BrakeLevel:         round4(level),
			BrakeLevelDiscrete: disc,
			MaxDecelMps2:       round3(aMax),
			FullBrakeExitMps:   round3(outFull),
			ReleasedExitMps:    round3(outFree),
		})
	}

	// ---- Continuous verification profile ----
	prof := Simulate(secs, v0, cut, levels, opt, targetS)
	out.Profile = prof
	res.CoupleSpeedMps = round3(prof.EndV)
	res.CoupleSpeedKmh = round2(Kmh(prof.EndV))
	res.TravelSec = round1(prof.EndT)
	res.MinSpeedMps = round3(prof.MinV)
	res.BrakeEnergyKJ = round1(brakeEnergyKJ)

	if prof.Stopped || prof.MinV < opt.MinRollSpeedMps {
		feasible = false
		res.Warnings = append(res.Warnings, fmt.Sprintf(
			"全程最低速度 %.2f m/s 低于临界 %.2f m/s，存在停在半路风险", prof.MinV, opt.MinRollSpeedMps))
	}
	if prof.EndV < opt.CoupleMinMps-0.05 || prof.EndV > opt.CoupleMaxMps+0.05 {
		feasible = false
		res.Warnings = append(res.Warnings, fmt.Sprintf(
			"预测连挂速度 %.2f m/s (%.1f km/h) 超出允许带 [%.2f, %.2f] m/s",
			prof.EndV, Kmh(prof.EndV), opt.CoupleMinMps, opt.CoupleMaxMps))
	}

	// Explicit turnout speed-limit verification on the final profile.
	if maxV, id := MaxTurnoutSpeed(secs, prof); id != "" {
		var limit float64
		for i := range secs {
			if secs[i].Turnout != nil && secs[i].Turnout.ID == id {
				limit = secs[i].Turnout.SpeedLimitMps
			}
		}
		if limit > 0 && maxV > limit+0.15 {
			feasible = false
			res.Warnings = append(res.Warnings, fmt.Sprintf(
				"道岔 %s 区内最高速度 %.2f m/s (%.1f km/h) 超过限速 %.2f m/s", id, maxV, Kmh(maxV), limit))
		}
	}

	// ---- Discrete brake-grade advisory: best grade combination per cut ----
	// The service commands continuous exit speeds (the controller closes the
	// loop on them); the discrete grades are the field brake settings. Search
	// the Cartesian product of allowed grades so the advisory reflects the
	// best the fixed-grade logic can do end-to-end. Skipped in the fast
	// headway-search path (advisory=false).
	if advisory {
		bestDiscLevels := map[string]float64{}
		var bestDiscProf *Profile
		bestScore := math.Inf(1)
		sets := make([][]float64, len(stageR))
		product := 1
		for i, r := range stageR {
			sets[i] = r.Levels
			if len(sets[i]) == 0 {
				sets[i] = []float64{0, 0.15, 0.3, 0.5, 0.7, 1}
			}
			product *= len(sets[i])
		}
		if product <= 4096 {
			for _, combo := range enumerateCombos(sets) {
				dl := map[string]float64{}
				for i, r := range stageR {
					dl[r.ID] = combo[i]
				}
				dp := Simulate(secs, v0, cut, dl, opt, targetS)
				score := math.Abs(dp.EndV - opt.CoupleTargetMps)
				if dp.Stopped {
					score += 1000
				}
				if dp.EndV > opt.CoupleMaxMps {
					score += dp.EndV - opt.CoupleMaxMps
				}
				if dp.EndV < opt.CoupleMinMps {
					score += opt.CoupleMinMps - dp.EndV
				}
				if score < bestScore {
					bestScore = score
					bestDiscProf = dp
					for id, lv := range dl {
						bestDiscLevels[id] = lv
					}
				}
			}
		} else {
			for _, st := range res.Stages {
				bestDiscLevels[st.RetarderID] = st.BrakeLevelDiscrete
			}
			bestDiscProf = Simulate(secs, v0, cut, bestDiscLevels, opt, targetS)
		}
		out.DiscreteProfile = bestDiscProf
		res.DiscreteCoupleMps = round3(bestDiscProf.EndV)
		if bestDiscProf.Stopped || bestDiscProf.EndV > opt.CoupleMaxMps+0.2 || bestDiscProf.EndV < opt.CoupleMinMps-0.2 {
			res.Warnings = append(res.Warnings, fmt.Sprintf(
				"离散制动级位最优组合 %v 下连挂速度 %.2f m/s (%.1f km/h) 仍偏离目标，现场应以连续出口速度设定值闭环控制",
				bestDiscLevels, bestDiscProf.EndV, Kmh(bestDiscProf.EndV)))
		}
	}

	res.Feasible = feasible
	out.Result = res
	return out
}

// turnoutCeiling returns the maximum admissible R1 exit speed (m/s) such that
// every turnout zone in the free run after the first retarder stays within
// its speed limit. Returns 0 when no turnout imposes a limit.
func turnoutCeiling(secs []Section, rIdx []int, cut *Cut, opt Options) float64 {
	first := rIdx[0]
	end := len(secs)
	if len(rIdx) > 1 {
		end = rIdx[1]
	}
	run := secs[first+1 : end]
	hasLimit := false
	for i := range run {
		if run[i].Turnout != nil && run[i].Turnout.SpeedLimitMps > 0 {
			hasLimit = true
		}
	}
	if !hasLimit {
		return 0
	}
	worstExcess := func(e1 float64) float64 {
		prof := Simulate(run, e1, cut, nil, opt, 0)
		s := 0.0
		excess := 0.0
		for i := range run {
			sec := run[i]
			if sec.Turnout != nil && sec.Turnout.SpeedLimitMps > 0 {
				zoneMax := 0.0
				for _, smp := range prof.Samples {
					if smp.S >= s-1e-9 && smp.S <= s+sec.LengthM+1e-9 && smp.V > zoneMax {
						zoneMax = smp.V
					}
				}
				if d := zoneMax - sec.Turnout.SpeedLimitMps; d > excess {
					excess = d
				}
			}
			s += sec.LengthM
		}
		return excess
	}
	const lo, hi = 0.4, 12.0
	if worstExcess(lo) > 0 {
		return lo // even the floor violates; planner will flag infeasibility
	}
	if worstExcess(hi) <= 0 {
		return hi
	}
	l, h := lo, hi
	for i := 0; i < 40; i++ {
		m := 0.5 * (l + h)
		if worstExcess(m) > 0 {
			h = m
		} else {
			l = m
		}
	}
	return 0.5 * (l + h)
}

func indexOfRetarder(rIdx []int, secIndex int) int {
	for j, ri := range rIdx {
		if ri == secIndex {
			return j
		}
	}
	return -1
}

// enumerateCombos returns the Cartesian product of the per-stage level sets.
func enumerateCombos(sets [][]float64) [][]float64 {
	combos := [][]float64{{}}
	for _, set := range sets {
		next := make([][]float64, 0, len(combos)*len(set))
		for _, c := range combos {
			for _, l := range set {
				cc := make([]float64, 0, len(c)+1)
				cc = append(cc, c...)
				cc = append(cc, l)
				next = append(next, cc)
			}
		}
		combos = next
	}
	return combos
}

func round1(x float64) float64 { return mathRound(x, 1) }
func round2(x float64) float64 { return mathRound(x, 2) }
func round3(x float64) float64 { return mathRound(x, 3) }
func round4(x float64) float64 { return mathRound(x, 4) }

func mathRound(x float64, digits int) float64 {
	p := math.Pow(10, float64(digits))
	return math.Round(x*p) / p
}
