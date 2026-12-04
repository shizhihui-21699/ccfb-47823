package hump

// LaunchTimes returns the absolute crest-crossing time (seconds) of each cut
// in plan order. Gap i is the interval between cut i and cut i+1; it comes
// from Options.LaunchGapsSec when provided, otherwise the uniform
// LaunchIntervalSec.
func LaunchTimes(n int, opt Options) []float64 {
	t := make([]float64, n)
	for i := 1; i < n; i++ {
		gap := opt.LaunchIntervalSec
		if i-1 < len(opt.LaunchGapsSec) && opt.LaunchGapsSec[i-1] > 0 {
			gap = opt.LaunchGapsSec[i-1]
		}
		t[i] = t[i-1] + gap
	}
	return t
}

// CheckHeadways verifies, for every consecutive cut pair and every shared
// turnout whose route position differs (the switch must convert between the
// two cuts), that the trailing cut's front reaches the upstream edge of the
// switch zone only after the leading cut's tail has cleared the downstream
// edge and the switch has had ConvertSec + margin to convert.
//
// Geometric clearance accounts for the whole cut length: the leading cut's
// rear clears zone end [EndS] when its front reference reaches EndS + L_cut.
func CheckHeadways(yard *Yard, plans []*PlannedCut, opt Options) []HeadwayCheck {
	launches := LaunchTimes(len(plans), opt)
	var checks []HeadwayCheck

	for i := 0; i+1 < len(plans); i++ {
		a, b := plans[i], plans[i+1]
		passesA := make(map[string]TurnoutPass, len(a.Route.Passes))
		for _, p := range a.Route.Passes {
			passesA[p.TurnoutID] = p
		}
		for _, pb := range b.Route.Passes {
			pa, shared := passesA[pb.TurnoutID]
			if !shared || pa.Branch == pb.Branch {
				// No route-position change at this switch -> no conversion.
				continue
			}
			sw, ok := yard.Turnouts[pb.TurnoutID]
			if !ok {
				continue
			}
			required := sw.ConvertSec + opt.SwitchMarginSec

			tClearA := launches[i] + a.Profile.TimeAt(pa.EndS+a.Cut.LengthM)
			tEnterB := launches[i+1] + b.Profile.TimeAt(pb.StartS)
			gap := tEnterB - tClearA
			margin := gap - required

			checks = append(checks, HeadwayCheck{
				PairIndex:        i,
				PairIndexA:       i,
				PairIndexB:       i + 1,
				CutA:             a.Cut.ID,
				CutB:             b.Cut.ID,
				TurnoutID:        pb.TurnoutID,
				BranchA:          pa.Branch,
				BranchB:          pb.Branch,
				ConversionReqSec: round2(required),
				ActualGapSec:     round2(gap),
				MarginSec:        round2(margin),
				OK:               gap >= required,
			})
		}
	}
	return checks
}

// Violations returns the failing checks.
func Violations(checks []HeadwayCheck) []HeadwayCheck {
	var out []HeadwayCheck
	for _, c := range checks {
		if !c.OK {
			out = append(out, c)
		}
	}
	return out
}

// WorstViolation returns the violation with the smallest margin.
func WorstViolation(vs []HeadwayCheck) *HeadwayCheck {
	if len(vs) == 0 {
		return nil
	}
	w := vs[0]
	for _, v := range vs[1:] {
		if v.MarginSec < w.MarginSec {
			w = v
		}
	}
	return &w
}
