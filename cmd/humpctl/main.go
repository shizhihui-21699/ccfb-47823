// Command humpctl computes hump-yard retarder exit speeds from a classification
// plan JSON file and prints a human-readable report (or full JSON with -json).
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"text/tabwriter"

	"humpcontrol/pkg/hump"
)

func main() {
	planPath := flag.String("f", "examples/plan.json", "path to classification plan JSON")
	asJSON := flag.Bool("json", false, "print full JSON response")
	flag.Parse()

	raw, err := os.ReadFile(*planPath)
	if err != nil {
		fatalf("read plan %s: %v", *planPath, err)
	}
	var req hump.PlanRequest
	if err := json.Unmarshal(raw, &req); err != nil {
		fatalf("parse plan %s: %v", *planPath, err)
	}

	svc := hump.NewService(hump.DefaultYard())
	resp, err := svc.Compute(req)
	if err != nil {
		fatalf("compute plan: %v", err)
	}

	if *asJSON {
		enc := json.NewEncoder(os.Stdout)
		enc.SetIndent("", "  ")
		if err := enc.Encode(resp); err != nil {
			fatalf("encode response: %v", err)
		}
		return
	}
	printReport(resp)
}

func fatalf(format string, args ...any) {
	fmt.Fprintf(os.Stderr, "humpctl: "+format+"\n", args...)
	os.Exit(1)
}

func printReport(r *hump.PlanResponse) {
	fmt.Printf("驼峰溜放速度控制计算报告 — %s\n", r.YardName)
	fmt.Printf("连挂目标 %.2f m/s (%.1f km/h)，允许带 [%.2f, %.2f] m/s；道岔裕量 %.1fs；默认推峰间隔 %.0fs；阻力系数 %.2f\n\n",
		r.Options.CoupleTargetMps, hump.Kmh(r.Options.CoupleTargetMps),
		r.Options.CoupleMinMps, r.Options.CoupleMaxMps,
		r.Options.SwitchMarginSec, r.Options.LaunchIntervalSec, r.Options.ResistanceFactor)

	w := tabwriter.NewWriter(os.Stdout, 0, 0, 2, ' ', 0)
	fmt.Fprintln(w, "顺序\t车组\t去向\t组成\t质量(t)\t长度(m)\tR1出口(km/h)\tR1级\tR2出口(km/h)\tR2级\t连挂(km/h)\t离散连挂\t行程(s)\t状态")
	for i, c := range r.Cuts {
		r1, r2 := stage(c, 1), stage(c, 2)
		r1Exit, r1Lev := "-", "-"
		if r1 != nil {
			r1Exit = fmt.Sprintf("%.1f", r1.ExitSpeedKmh)
			r1Lev = levelLabel(r1.BrakeLevelDiscrete)
		}
		r2Exit, r2Lev := "-", "-"
		if r2 != nil {
			r2Exit = fmt.Sprintf("%.1f", r2.ExitSpeedKmh)
			r2Lev = levelLabel(r2.BrakeLevelDiscrete)
		}
		status := "OK"
		if !c.Feasible {
			status = "不可行"
		}
		fmt.Fprintf(w, "%d\t%s\t%s\t%s\t%.1f\t%.0f\t%s\t%s\t%s\t%s\t%.1f\t%.1f\t%.0f\t%s\n",
			i+1, c.CutID, c.TrackID, c.CarsSummary, c.MassT, c.LengthM,
			r1Exit, r1Lev, r2Exit, r2Lev, c.CoupleSpeedKmh, hump.Kmh(c.DiscreteCoupleMps),
			c.TravelSec, status)
	}
	w.Flush()

	if len(r.Adjustments) > 0 {
		fmt.Println("\n间隔调整（头部道岔时间不足 → 降低后行车组一部位出口速度）:")
		for _, a := range r.Adjustments {
			fmt.Printf("  #%d 车组 %s @ %s: R1出口 %.2f → %.2f m/s (%.1f → %.1f km/h)\n",
				a.Iteration, a.CutID, a.TurnoutID, a.FromExitMps, a.ToExitMps,
				hump.Kmh(a.FromExitMps), hump.Kmh(a.ToExitMps))
			fmt.Printf("      %s\n", a.Reason)
		}
	}

	fmt.Println("\n道岔间隔校核:")
	w2 := tabwriter.NewWriter(os.Stdout, 0, 0, 2, ' ', 0)
	fmt.Fprintln(w2, "相邻车组\t道岔\t分支(A→B)\t要求(s)\t实际间隔(s)\t裕量(s)\t结论")
	for _, h := range r.Headways {
		verdict := "满足"
		if !h.OK {
			verdict = "不足!"
		}
		fmt.Fprintf(w2, "%s→%s\t%s\t%s→%s\t%.1f\t%.1f\t%+.1f\t%s\n",
			h.CutA, h.CutB, h.TurnoutID, h.BranchA, h.BranchB,
			h.ConversionReqSec, h.ActualGapSec, h.MarginSec, verdict)
	}
	w2.Flush()

	if len(r.Conflicts) > 0 {
		fmt.Println("\n冲突/告警:")
		for _, c := range r.Conflicts {
			fmt.Printf("  [%s] %s\n", c.Type, c.Message)
			if c.SuggestedLaunchIntervalSec > 0 {
				fmt.Printf("      建议将推峰间隔提高到约 %.0f s，或调整溜放顺序/路由\n", c.SuggestedLaunchIntervalSec)
			}
		}
	}

	k := r.KPI
	fmt.Printf("\n整列指标: 车组 %d（可行 %d）；道岔校核 %d 项（违规 %d）；调整 %d 次\n",
		k.Cuts, k.FeasibleCuts, k.HeadwayChecks, k.Violations, k.Adjustments)
	fmt.Printf("连挂速度区间 %.2f–%.2f km/h；最小道岔裕量 %.1f s；一部位平均出口 %.1f km/h\n",
		k.MinCoupleKmh, k.MaxCoupleKmh, k.MinHeadwayMarginSec, k.MeanFirstExitKmh)
	fmt.Printf("减速器总制动能 %.2f MJ；各车组溜放总历时 %.0f s\n", k.TotalBrakeEnergyMJ, k.TotalRollTimeSec)

	// Per-cut warnings (only when present).
	for _, c := range r.Cuts {
		if len(c.Warnings) > 0 {
			fmt.Printf("\n车组 %s 提示:\n", c.CutID)
			for _, msg := range c.Warnings {
				fmt.Printf("  - %s\n", msg)
			}
		}
	}

	if k.Violations > 0 || k.FeasibleCuts < k.Cuts {
		os.Exit(2)
	}
}

func stage(c hump.CutResult, stage int) *hump.StageResult {
	for i := range c.Stages {
		if c.Stages[i].Stage == stage {
			return &c.Stages[i]
		}
	}
	return nil
}

// levelLabel renders a discrete brake fraction as a grade label.
func levelLabel(level float64) string {
	switch {
	case level <= 0.01:
		return "缓解"
	case level < 0.4:
		return "Ⅰ级"
	case level < 0.7:
		return "Ⅱ级"
	case level < 0.95:
		return "Ⅲ级"
	default:
		return "Ⅳ级"
	}
}
