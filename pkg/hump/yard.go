package hump

import "fmt"

// DefaultYard builds the reference 6-track hump yard used by the CLI, the
// HTTP service and the tests. Geometry is a planning model, not a surveyed
// layout, tuned so that the energy budget matches a typical hump:
//
//	crest s=0 (v0 = 1.6 m/s push speed)
//	  -> short steep acceleration grades (20‰ + 8‰), ~1.3 m total drop
//	  -> R1 一部位间隔减速器 (shared, s=90..116)
//	  -> connector -> ladder SW1..SW6 分路道岔 (30 m switch sections,
//	     1.1 s conversion, 6.0 m/s passage limit)
//	       route to Dk passes SW1..SW(k-1) straight and diverges at SWk
//	  -> diverging curve lead (R=350 m)
//	  -> R2-Dk 二部位目的减速器 (per track, 22 m)
//	  -> 调车线 Dk (240 m, 0.6‰ downhill) to buffer
//
// Each track carries an initial parked consist (InitialStandingM); as cuts
// are planned in order, the contact point moves toward the buffer as earlier
// cuts are added to the same track.
func DefaultYard() *Yard {
	y := &Yard{
		Name:          "示范编组站驼峰场(6条调车线)",
		CrestSpeedMps: 1.6,
		Tracks:        map[string]*Track{},
		Routes:        map[string]*Route{},
		Turnouts:      map[string]*Turnout{},
		Retarders:     map[string]*Retarder{},
	}

	// Stage-1 interval retarder: constant-force rail brake, 26 kN per
	// wheelset at full level (equivalent decel capped at 2.0 m/s^2 for the
	// lightest cuts, which otherwise would over-brake).
	r1 := &Retarder{
		ID: "R1", Name: "一部位间隔减速器", Stage: 1,
		ForcePerAxleN: 26000, MaxDecelMps2: 1.0, MaxDecelCapMps2: 2.0,
		Levels: []float64{0, 0.15, 0.3, 0.5, 0.7, 1},
	}
	y.Retarders[r1.ID] = r1

	// Six classification tracks with initial standing consists (metres of
	// parked cars measured from the buffer end).
	standing := map[string]float64{
		"D1": 55, "D2": 90, "D3": 35, "D4": 120, "D5": 60, "D6": 120,
	}
	for k := 1; k <= 6; k++ {
		id := trackID(k)
		y.Tracks[id] = &Track{
			ID: id, Name: lineName(k), LengthM: 240,
			InitialStandingM: standing[id],
		}
		r2 := &Retarder{
			ID: fmtID("R2-D", k), Name: fmt.Sprintf("二部位目的减速器·%s", lineName(k)), Stage: 2,
			ForcePerAxleN: 24000, MaxDecelMps2: 0.9, MaxDecelCapMps2: 1.8,
			Levels: []float64{0, 0.15, 0.3, 0.5, 0.7, 1},
		}
		y.Retarders[r2.ID] = r2
	}

	for k := 1; k <= 6; k++ {
		sw := &Turnout{
			ID: fmtID("SW", k), Name: fmt.Sprintf("%s分路道岔", lineName(k)),
			ConvertSec:    1.1,
			SpeedLimitMps: 6.0, // ~21.6 km/h controlled passage through the switch
		}
		y.Turnouts[sw.ID] = sw
	}

	// Shared prefix from crest to the ladder throat. Total drop to R1
	// entrance (s=90) is about 1.3 m, giving ~5 m/s for a nominal cut.
	prefix := []Section{
		{ID: "crest-accel-1", Kind: "approach", LengthM: 50, Grade: 0.020},
		{ID: "crest-accel-2", Kind: "grade", LengthM: 40, Grade: 0.008},
		{ID: "R1-zone", Kind: "retarder", LengthM: 26, Grade: 0.006, Retarder: r1},
		{ID: "r1-connector", Kind: "grade", LengthM: 30, Grade: 0.005},
	}

	for k := 1; k <= 6; k++ {
		tid := trackID(k)
		r2 := y.Retarders[fmtID("R2-D", k)]
		swK := y.Turnouts[fmtID("SW", k)]

		secs := make([]Section, 0, 16)
		secs = append(secs, cloneSections(prefix)...)

		// Ladder: routes to Dk pass SW1..SW(k-1) straight with the
		// inter-switch connectors, then reach SWk where they diverge.
		for j := 1; j < k; j++ {
			swj := y.Turnouts[fmtID("SW", j)]
			secs = append(secs, turnoutSection(swj, "straight"))
			secs = append(secs, Section{
				ID: fmtID("ladder-c", j), Kind: "grade",
				LengthM: 22, Grade: 0.004,
			})
		}
		secs = append(secs, turnoutSection(swK, tid))

		// Branch tail: diverging curve, destination retarder, track.
		secs = append(secs,
			Section{ID: fmtID("lead-curve", k), Kind: "curve", LengthM: 48, Grade: 0.003, RadiusM: 350},
			Section{ID: fmtID("R2-zone", k), Kind: "retarder", LengthM: 22, Grade: 0.002, Retarder: r2},
			Section{ID: fmtID("track", k), Kind: "track", LengthM: y.Tracks[tid].LengthM, Grade: 0.0006},
		)

		route := &Route{TrackID: tid, Sections: secs}
		s := 0.0
		for i := range secs {
			sec := &route.Sections[i]
			start, end := s, s+sec.LengthM
			if sec.Turnout != nil {
				route.Passes = append(route.Passes, TurnoutPass{
					TurnoutID: sec.Turnout.ID, Branch: sec.Branch,
					StartS: start, EndS: end,
				})
			}
			if sec.Retarder != nil {
				route.Retarders = append(route.Retarders, RetarderPass{
					RetarderID: sec.Retarder.ID, Stage: sec.Retarder.Stage,
					SectionIndex: i, StartS: start, EndS: end,
				})
			}
			s = end
		}
		route.BufferS = s
		y.Routes[tid] = route
	}
	return y
}

func turnoutSection(sw *Turnout, branch string) Section {
	return Section{
		ID: "sw-zone-" + sw.ID, Kind: "turnout",
		LengthM: 30, Grade: 0.002, ExtraW: 2.2,
		Turnout: sw, Branch: branch,
	}
}

func cloneSections(in []Section) []Section {
	out := make([]Section, len(in))
	copy(out, in)
	return out
}

func trackID(k int) string { return fmtID("D", k) }

func lineName(k int) string {
	return fmt.Sprintf("%d道", k)
}

// fmtID builds identifiers such as SW1 or R2-D6 without pulling in fmt in
// every helper.
func fmtID(prefix string, k int) string {
	digits := ""
	if k == 0 {
		digits = "0"
	}
	for k > 0 {
		digits = string(rune('0'+k%10)) + digits
		k /= 10
	}
	return prefix + digits
}
