package hump

import (
	"encoding/json"
	"os"
	"path/filepath"
	"testing"
)

func sampleRequest(t *testing.T) PlanRequest {
	t.Helper()
	path := filepath.Join("..", "..", "examples", "plan.json")
	raw, err := os.ReadFile(path)
	if err != nil {
		t.Fatalf("read sample plan: %v", err)
	}
	var req PlanRequest
	if err := json.Unmarshal(raw, &req); err != nil {
		t.Fatalf("parse sample plan: %v", err)
	}
	return req
}

func TestResistanceEmptyHeavierThanLoaded(t *testing.T) {
	empty, err := ResolveCut(CutInput{ID: "e", TrackID: "D1", Cars: []CarInput{{Type: "C70", State: "empty", Count: 12}}})
	if err != nil {
		t.Fatal(err)
	}
	loaded, err := ResolveCut(CutInput{ID: "l", TrackID: "D1", Cars: []CarInput{{Type: "C70", State: "loaded", Count: 12}}})
	if err != nil {
		t.Fatal(err)
	}
	for _, v := range []float64{0.5, 2.0, 4.0, 6.0} {
		we := empty.UnitResistanceNperKN(v, 1)
		wl := loaded.UnitResistanceNperKN(v, 1)
		if we <= wl*1.5 {
			t.Errorf("v=%.1f: empty unit resistance %.3f should be well above loaded %.3f", v, we, wl)
		}
	}
	// Resistance grows with speed (speed-squared term).
	if empty.UnitResistanceNperKN(6, 1) <= empty.UnitResistanceNperKN(1, 1) {
		t.Error("resistance should increase with speed")
	}
	// Mass/length bookkeeping.
	if empty.MassKg != 12*23800 {
		t.Errorf("empty mass = %.0f", empty.MassKg)
	}
	if loaded.MassKg != 12*(23800+70000) {
		t.Errorf("loaded mass = %.0f", loaded.MassKg)
	}
	if loaded.LengthM != 12*14.0 {
		t.Errorf("cut length = %.1f", loaded.LengthM)
	}
}

func TestBackwardForwardRoundTrip(t *testing.T) {
	cut, err := ResolveCut(CutInput{ID: "c", TrackID: "D1", Cars: []CarInput{{Type: "C70", State: "loaded", Count: 4}}})
	if err != nil {
		t.Fatal(err)
	}
	opt := DefaultOptions()
	sec := Section{ID: "s", Kind: "track", LengthM: 120, Grade: 0.001}
	vIn := 3.5
	vOut := integrateSectionExit(sec, vIn, 0, opt.ResistanceFactor, opt.StepM, cut)
	vBack := backwardSectionEntry(sec, vOut, 0, opt.ResistanceFactor, opt.StepM, cut)
	if d := absFloat(vBack - vIn); d > 1e-3 {
		t.Errorf("backward/forward round trip mismatch: in=%.5f out=%.5f back=%.5f d=%.2e", vIn, vOut, vBack, d)
	}
}

func TestSamplePlanAllFeasibleAndHeadwaysClear(t *testing.T) {
	req := sampleRequest(t)
	resp, err := NewService(DefaultYard()).Compute(req)
	if err != nil {
		t.Fatalf("Compute: %v", err)
	}
	if len(resp.Cuts) != 8 {
		t.Fatalf("got %d cut results", len(resp.Cuts))
	}
	for _, c := range resp.Cuts {
		if !c.Feasible {
			t.Errorf("cut %s not feasible: %v", c.CutID, c.Warnings)
		}
		if c.CoupleSpeedMps < req.Options.CoupleMinMps-0.05 || c.CoupleSpeedMps > req.Options.CoupleMaxMps+0.05 {
			t.Errorf("cut %s coupling speed %.3f out of band", c.CutID, c.CoupleSpeedMps)
		}
		if absFloat(c.CoupleSpeedMps-req.Options.CoupleTargetMps) > 0.03 {
			t.Errorf("cut %s coupling %.3f not on target %.2f", c.CutID, c.CoupleSpeedMps, req.Options.CoupleTargetMps)
		}
		if len(c.Stages) != 2 {
			t.Errorf("cut %s has %d stages, want 2", c.CutID, len(c.Stages))
		}
		for _, st := range c.Stages {
			if st.ExitSpeedMps < st.FullBrakeExitMps-0.02 || st.ExitSpeedMps > st.ReleasedExitMps+0.02 {
				t.Errorf("cut %s stage %s exit %.3f outside achievable [%.3f, %.3f]",
					c.CutID, st.RetarderID, st.ExitSpeedMps, st.FullBrakeExitMps, st.ReleasedExitMps)
			}
			if st.ExitSpeedKmh <= 0 || st.ExitSpeedKmh > 40 {
				t.Errorf("cut %s stage %s implausible exit km/h %.1f", c.CutID, st.RetarderID, st.ExitSpeedKmh)
			}
		}
	}
	if resp.KPI.Violations != 0 {
		for _, h := range resp.Headways {
			if !h.OK {
				t.Errorf("unresolved headway violation: %s->%s @ %s gap=%.1f req=%.1f",
					h.CutA, h.CutB, h.TurnoutID, h.ActualGapSec, h.ConversionReqSec)
			}
		}
	}
	if len(resp.Adjustments) < 2 {
		t.Errorf("sample schedule should trigger headway adjustments, got %d", len(resp.Adjustments))
	}
	if resp.KPI.MinHeadwayMarginSec < 0 {
		t.Errorf("min headway margin %.2f negative", resp.KPI.MinHeadwayMarginSec)
	}
	// Every adjustment must lower the trailing cut's first-stage exit.
	for _, a := range resp.Adjustments {
		if a.ToExitMps >= a.FromExitMps {
			t.Errorf("adjustment %s did not lower exit: %.2f -> %.2f", a.CutID, a.FromExitMps, a.ToExitMps)
		}
	}
}

func TestTightHeadwayIsResolvedByBrakingTrailingCut(t *testing.T) {
	req := PlanRequest{
		Options: func() Options { o := DefaultOptions(); o.LaunchIntervalSec = 3.0; return o }(),
		Cuts: []CutInput{
			{ID: "A", TrackID: "D1", Cars: []CarInput{{Type: "C80", State: "loaded", Count: 1}}},
			{ID: "B", TrackID: "D2", Cars: []CarInput{{Type: "C70", State: "loaded", Count: 1}}},
		},
	}
	resp, err := NewService(DefaultYard()).Compute(req)
	if err != nil {
		t.Fatal(err)
	}
	if resp.KPI.Violations != 0 {
		t.Fatalf("expected solver to clear the tight pair, violations: %+v", resp.Conflicts)
	}
	if len(resp.Adjustments) == 0 {
		t.Fatal("expected a headway adjustment for the tight pair")
	}
	last := resp.Adjustments[len(resp.Adjustments)-1]
	if last.CutID != "B" {
		t.Errorf("expected trailing cut B to be adjusted, got %s", last.CutID)
	}
	for _, h := range resp.Headways {
		if h.CutA == "A" && h.CutB == "B" && (!h.OK || h.MarginSec < 0) {
			t.Errorf("pair still unsafe: %+v", h)
		}
	}
}

func TestSevereHeadwayConflictEscalatesWithSuggestion(t *testing.T) {
	req := PlanRequest{
		Options: func() Options { o := DefaultOptions(); o.LaunchIntervalSec = 1.0; return o }(),
		Cuts: []CutInput{
			// Long slow empty cut diverging at SW2: its tail clears the switch
			// zone only after a long passage.
			{ID: "L", TrackID: "D2", Cars: []CarInput{{Type: "C70", State: "empty", Count: 12}}},
			// Fast single following with a 1 s crest gap.
			{ID: "S", TrackID: "D3", Cars: []CarInput{{Type: "P70", State: "loaded", Count: 1}}},
		},
	}
	resp, err := NewService(DefaultYard()).Compute(req)
	if err != nil {
		t.Fatal(err)
	}
	found := false
	for _, c := range resp.Conflicts {
		if c.Type == "headway" {
			found = true
			if c.SuggestedLaunchIntervalSec <= 0 {
				t.Errorf("conflict should suggest a larger crest interval: %+v", c)
			}
		}
	}
	if !found {
		t.Fatalf("expected an escalated headway conflict for the impossible schedule, got %+v", resp.Conflicts)
	}
}

func TestTrackOccupancyAdvancesContactPoint(t *testing.T) {
	req := PlanRequest{
		Options: DefaultOptions(),
		Cuts: []CutInput{
			{ID: "C1", TrackID: "D1", Cars: []CarInput{{Type: "C70", State: "loaded", Count: 6}}},  // 84 m
			{ID: "C2", TrackID: "D1", Cars: []CarInput{{Type: "P70", State: "empty", Count: 5}}}, // 82.5 m
		},
	}
	resp, err := NewService(DefaultYard()).Compute(req)
	if err != nil {
		t.Fatal(err)
	}
	if resp.Cuts[0].StandingBeforeM != 55 {
		t.Errorf("C1 standing before = %.1f, want 55", resp.Cuts[0].StandingBeforeM)
	}
	want := 55 + 84.0
	if resp.Cuts[1].StandingBeforeM != want {
		t.Errorf("C2 standing before = %.1f, want %.1f (earlier cut added)", resp.Cuts[1].StandingBeforeM, want)
	}
	// Same track => no switch conversion check between them.
	if len(resp.Headways) != 0 {
		t.Errorf("same-track pair should produce no turnout checks, got %d", len(resp.Headways))
	}
	for _, c := range resp.Cuts {
		if !c.Feasible {
			t.Errorf("%s infeasible: %v", c.CutID, c.Warnings)
		}
	}
}

func TestRequestValidation(t *testing.T) {
	svc := NewService(DefaultYard())
	if _, err := svc.Compute(PlanRequest{}); err == nil {
		t.Error("empty plan should fail")
	}
	if _, err := svc.Compute(PlanRequest{Cuts: []CutInput{
		{ID: "x", TrackID: "NOPE", Cars: []CarInput{{Type: "C70", Count: 1}}},
	}}); err == nil {
		t.Error("unknown track should fail")
	}
	if _, err := svc.Compute(PlanRequest{Cuts: []CutInput{
		{ID: "x", TrackID: "D1", Cars: []CarInput{{Type: "NOPE", Count: 1}}},
	}}); err == nil {
		t.Error("unknown car type should fail")
	}
}

func TestLaunchTimesGapsOverride(t *testing.T) {
	opt := DefaultOptions()
	opt.LaunchGapsSec = []float64{10, 20}
	lt := LaunchTimes(3, opt)
	if lt[0] != 0 || lt[1] != 10 || lt[2] != 30 {
		t.Errorf("launch times = %v", lt)
	}
}

func absFloat(x float64) float64 {
	if x < 0 {
		return -x
	}
	return x
}
