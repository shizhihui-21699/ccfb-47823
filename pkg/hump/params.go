package hump

import (
	"fmt"
	"strings"
)

// ResistCoeffs are the coefficients of the unit running-resistance law
//
//	w0(v_kmh) [N/kN] = A + B*v + C*v^2
//
// used for a car in a given load state. Values are planning values in the
// range used by hump-yard calculations for Chinese freight stock
// (易行车/重车 ~1.0-1.3 N/kN at low speed; 难行车/空车 ~2.3-2.8 N/kN).
type ResistCoeffs struct {
	A float64
	B float64
	C float64
}

// CarTypeSpec is the nominal rolling-stock data for a car code.
type CarTypeSpec struct {
	Code        string
	Name        string
	TareKg      float64
	NominalLoadKg float64
	LengthM     float64
	Axles       int
	CdA         float64
	LoadedW     ResistCoeffs
	EmptyW      ResistCoeffs
}

// CarTypeDB is the built-in rolling-stock table. Parameter choices (this is
// the "阻力参数你设" part of the task): empty cars are modelled as
// high-resistance 难行车 and loaded cars as low-resistance 易行车, with the
// speed-squared term capturing the increase at the higher exit speeds.
var CarTypeDB = map[string]CarTypeSpec{
	"C70": {
		Code: "C70", Name: "C70 通用敞车",
		TareKg: 23800, NominalLoadKg: 70000, LengthM: 14.0, Axles: 4, CdA: 0.55,
		LoadedW: ResistCoeffs{1.05, 0.0040, 0.000110},
		EmptyW:  ResistCoeffs{2.40, 0.0062, 0.000160},
	},
	"C64": {
		Code: "C64", Name: "C64 敞车",
		TareKg: 22500, NominalLoadKg: 61000, LengthM: 13.4, Axles: 4, CdA: 0.50,
		LoadedW: ResistCoeffs{1.10, 0.0042, 0.000120},
		EmptyW:  ResistCoeffs{2.50, 0.0065, 0.000170},
	},
	"C80": {
		Code: "C80", Name: "C80 运煤敞车",
		TareKg: 20000, NominalLoadKg: 80000, LengthM: 12.0, Axles: 4, CdA: 0.50,
		LoadedW: ResistCoeffs{0.95, 0.0038, 0.000100},
		EmptyW:  ResistCoeffs{2.30, 0.0060, 0.000150},
	},
	"P70": {
		Code: "P70", Name: "P70 棚车",
		TareKg: 24600, NominalLoadKg: 70000, LengthM: 16.5, Axles: 4, CdA: 0.95,
		LoadedW: ResistCoeffs{1.15, 0.0045, 0.000130},
		EmptyW:  ResistCoeffs{2.60, 0.0070, 0.000180},
	},
	"P62": {
		Code: "P62", Name: "P62 棚车",
		TareKg: 24000, NominalLoadKg: 60000, LengthM: 16.5, Axles: 4, CdA: 0.95,
		LoadedW: ResistCoeffs{1.20, 0.0046, 0.000135},
		EmptyW:  ResistCoeffs{2.65, 0.0072, 0.000185},
	},
	"G70": {
		Code: "G70", Name: "G70 罐车",
		TareKg: 23600, NominalLoadKg: 70000, LengthM: 12.2, Axles: 4, CdA: 0.70,
		LoadedW: ResistCoeffs{1.12, 0.0043, 0.000120},
		EmptyW:  ResistCoeffs{2.70, 0.0072, 0.000190},
	},
	"N17": {
		Code: "N17", Name: "N17 平车",
		TareKg: 20500, NominalLoadKg: 60000, LengthM: 15.4, Axles: 4, CdA: 0.45,
		LoadedW: ResistCoeffs{1.08, 0.0041, 0.000115},
		EmptyW:  ResistCoeffs{2.45, 0.0064, 0.000165},
	},
}

// SupportedCarTypes lists the codes accepted in plan input.
func SupportedCarTypes() []string {
	return []string{"C70", "C64", "C80", "P70", "P62", "G70", "N17"}
}

// ResolveCut expands a CutInput (car groups with counts and optional
// overrides) into a resolved Cut with per-car physical parameters.
func ResolveCut(in CutInput) (*Cut, error) {
	if len(in.Cars) == 0 {
		return nil, fmt.Errorf("cut %q: no cars", in.ID)
	}
	cut := &Cut{ID: in.ID, TrackID: strings.TrimSpace(in.TrackID)}
	if in.CrestSpeedMps != nil {
		cut.CrestSpeedMps = *in.CrestSpeedMps
	}
	for gi, g := range in.Cars {
		code := strings.ToUpper(strings.TrimSpace(g.Type))
		spec, ok := CarTypeDB[code]
		if !ok {
			return nil, fmt.Errorf("cut %q car group %d: unsupported car type %q (supported: %s)",
				in.ID, gi, g.Type, strings.Join(SupportedCarTypes(), ", "))
		}
		state := strings.ToLower(strings.TrimSpace(g.State))
		if state == "" {
			state = "loaded"
		}
		if state != "loaded" && state != "empty" {
			return nil, fmt.Errorf("cut %q car group %d: state must be loaded or empty, got %q",
				in.ID, gi, g.State)
		}
		n := g.Count
		if n <= 0 {
			n = 1
		}
		tare := spec.TareKg
		if g.TareKg != nil {
			tare = *g.TareKg
		}
		load := 0.0
		if state == "loaded" {
			load = spec.NominalLoadKg
			if g.LoadKg != nil {
				load = *g.LoadKg
			}
		} else if g.LoadKg != nil {
			load = *g.LoadKg // explicit residual payload for "empty-ish" cars
		}
		length := spec.LengthM
		if g.LengthM != nil {
			length = *g.LengthM
		}
		axles := spec.Axles
		if g.Axles != nil {
			axles = *g.Axles
		}
		cda := spec.CdA
		if g.CdA != nil {
			cda = *g.CdA
		}
		w := spec.LoadedW
		if state == "empty" {
			w = spec.EmptyW
		}
		for i := 0; i < n; i++ {
			car := Car{
				Type: code, State: state,
				TareKg: tare, LoadKg: load,
				LengthM: length, Axles: axles, CdA: cda,
				W0A: w.A, W0B: w.B, W0C: w.C,
			}
			cut.Cars = append(cut.Cars, car)
			cut.MassKg += car.MassKg()
			cut.LengthM += length
			cut.Axles += axles
		}
	}
	if cut.TrackID == "" {
		return nil, fmt.Errorf("cut %q: track_id is required", in.ID)
	}
	return cut, nil
}
