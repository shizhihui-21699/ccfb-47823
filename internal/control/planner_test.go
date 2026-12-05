package control

import (
	"testing"

	"humpspeed/internal/config"
	"humpspeed/internal/domain"
	"humpspeed/internal/physics"
)

func loadDemoYard(t *testing.T) *domain.Yard {
	t.Helper()
	yard, err := config.LoadYard("../../configs/yard.json")
	if err != nil {
		t.Fatalf("加载演示站场失败: %v", err)
	}
	return yard
}

func demoEnv() domain.EnvCond {
	return domain.EnvCond{TempC: 5, WindSpeed: 3, CrestSpeed: 1.4}
}

func fullC70(n int) []domain.Car {
	cars := make([]domain.Car, n)
	for i := range cars {
		cars[i] = domain.Car{Type: domain.CarC70, MassT: 93.8, Cargo: domain.CargoGeneral}
	}
	return cars
}

func emptyC70(n int) []domain.Car {
	cars := make([]domain.Car, n)
	for i := range cars {
		cars[i] = domain.Car{Type: domain.CarC70, MassT: 23.8, Cargo: domain.CargoEmpty}
	}
	return cars
}

// 目的打靶：预测连挂速度必须落在给定速度带内。
func TestAimPurposeHitsBand(t *testing.T) {
	yard := loadDemoYard(t)
	pl := NewPlanner(yard)
	route := yard.Routes["T6"]
	segs := pl.segCache["T6"]
	env := demoEnv()
	band := [2]float64{1.0, 1.8}

	cases := []struct {
		name string
		cars []domain.Car
	}{
		{"单车空车", emptyC70(1)},
		{"长空车组", emptyC70(5)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			cut := domain.Cut{ID: "x", TrackID: "T6", Cars: tc.cars}
			g := physics.BuildGroup(cut, yard.CarSpecs, yard.Params)
			g.SetTemp(env.TempC, yard.Params)
			targetM := yard.Tracks["T6"].EntryAtM + 200 // 与演示计划同口径
			aim := AimPurpose(segs, g, env, yard.Params, route, yard,
				map[string]physics.Command{}, targetM, band)
			if aim.Overspeed || aim.Underspeed {
				t.Fatalf("打靶不可行: %s", aim.Warning)
			}
			if aim.ImpactSpeed < band[0]-0.1 || aim.ImpactSpeed > band[1]+0.1 {
				t.Fatalf("连挂速度 %.2f 落在速度带 %.2f~%.2f 之外", aim.ImpactSpeed, band[0], band[1])
			}
			if aim.ExitSpeed < aim.MinFeasible-0.01 {
				t.Fatalf("指令出口 %.2f 低于物理可达最低 %.2f", aim.ExitSpeed, aim.MinFeasible)
			}
		})
	}

	// 重车由目的制动位单独打靶能力不足时，应明确报 Overspeed 并给出物理最低出口，
	// 由上层 sharePurposeBrake 协调上游制动位（端到端测试覆盖协调结果）。
	gL := physics.BuildGroup(domain.Cut{Cars: fullC70(1)}, yard.CarSpecs, yard.Params)
	gL.SetTemp(env.TempC, yard.Params)
	hard := AimPurpose(segs, gL, env, yard.Params, route, yard,
		map[string]physics.Command{}, yard.Tracks["T6"].EntryAtM+300, band)
	if !hard.Overspeed {
		t.Fatalf("重车远距离打靶应报告目的位能力不足，实际 exit=%.2f impact=%.2f",
			hard.ExitSpeed, hard.ImpactSpeed)
	}
	if hard.MinFeasible <= 0 {
		t.Fatal("物理最低出口速度应大于 0")
	}
}

// 相同停留车距离下，空车所需目的出口速度应高于重车（空车阻力大、易途停）。
func TestEmptyNeedsHigherExitThanLoaded(t *testing.T) {
	yard := loadDemoYard(t)
	pl := NewPlanner(yard)
	route := yard.Routes["T7"]
	segs := pl.segCache["T7"]
	env := demoEnv()
	band := [2]float64{1.0, 1.8}
	targetM := yard.Tracks["T7"].EntryAtM + 400

	gE := physics.BuildGroup(domain.Cut{Cars: emptyC70(1)}, yard.CarSpecs, yard.Params)
	gE.SetTemp(env.TempC, yard.Params)
	gL := physics.BuildGroup(domain.Cut{Cars: fullC70(1)}, yard.CarSpecs, yard.Params)
	gL.SetTemp(env.TempC, yard.Params)

	aimE := AimPurpose(segs, gE, env, yard.Params, route, yard, map[string]physics.Command{}, targetM, band)
	aimL := AimPurpose(segs, gL, env, yard.Params, route, yard, map[string]physics.Command{}, targetM, band)
	if aimE.ExitSpeed <= aimL.ExitSpeed {
		t.Fatalf("空车出口 %.2f 应高于重车 %.2f", aimE.ExitSpeed, aimL.ExitSpeed)
	}
}

// 整列端到端：全部车组可行、连挂速度合规、道岔时刻满足出清+转换+裕量。
func TestSolveEndToEnd(t *testing.T) {
	yard := loadDemoYard(t)
	plan, err := config.LoadPlan("../../configs/plan.json")
	if err != nil {
		t.Fatal(err)
	}
	result := NewPlanner(yard).Solve(*plan)
	if len(result.Cuts) != len(plan.Cuts) {
		t.Fatalf("结果车组数 %d != 计划 %d", len(result.Cuts), len(plan.Cuts))
	}
	for _, cr := range result.Cuts {
		if cr.Status == "infeasible" {
			t.Fatalf("车组 %s 不可行: %v", cr.CutID, cr.Warnings)
		}
		cut := findCut(plan.Cuts, cr.CutID)
		lo, hi := CouplingBand(cut, yard.Params)
		// 仅当该钩是本股道首钩且股道初始为空时，才按空线末端余速判定
		if isFirstOnEmptyTrack(plan.Cuts, cut, yard) {
			if cr.CouplingSpeed > 1.0 {
				t.Fatalf("空线首钩 %s 末端余速 %.2f 偏大", cr.CutID, cr.CouplingSpeed)
			}
			continue
		}
		if cr.CouplingSpeed < lo-0.15 || cr.CouplingSpeed > hi+0.15 {
			t.Fatalf("车组 %s 连挂速度 %.2f 超出带 %.2f~%.2f", cr.CutID, cr.CouplingSpeed, lo, hi)
		}
	}
	// 道岔间隔硬约束：同方向相邻两钩在共用道岔上不得冲突（服务自身应保证）
	checkSwitchHeadway(t, yard, result, plan)
}

// 紧钩场景（推送速度提高、多方向连续分歧）：修复后必须满足全部道岔间隔约束。
func TestHeadwayRepairTriggersHold(t *testing.T) {
	yard := loadDemoYard(t)
	plan := domain.Plan{
		Name: "tight",
		Env:  domain.EnvCond{TempC: 10, CrestSpeed: 2.0}, // 高推送速度 → 紧钩
		Cuts: []domain.Cut{
			{ID: "A", TrackID: "T5", Cars: fullC70(1)},
			{ID: "B", TrackID: "T6", Cars: fullC70(1)}, // 与 A 在 SW1/SW2/SW3 分歧
			{ID: "C", TrackID: "T7", Cars: fullC70(1)},
			{ID: "D", TrackID: "T8", Cars: fullC70(1)},
		},
	}
	result := NewPlanner(yard).Solve(plan)
	checkSwitchHeadway(t, yard, result, &plan)
	for _, cr := range result.Cuts {
		if cr.Status == "infeasible" {
			t.Fatalf("紧钩场景出现不可行车组 %s: %v", cr.CutID, cr.Warnings)
		}
	}
}

// 人为制造必然的道岔冲突（两车摘钩间隔压缩到 1s），
// 验证修复逻辑确实投入停车等待或速度抑制，且修复后约束满足。
func TestForcedConflictRepairsByHold(t *testing.T) {
	yard := loadDemoYard(t)
	plan := domain.Plan{
		Name: "forced", Env: domain.EnvCond{TempC: 10, CrestSpeed: 14.0}, // 极端推送速度
		Cuts: []domain.Cut{
			{ID: "A", TrackID: "T5", Cars: fullC70(1)},
			{ID: "B", TrackID: "T6", Cars: fullC70(1)}, // 首分歧道岔必须转换
		},
	}
	result := NewPlanner(yard).Solve(plan)
	checkSwitchHeadway(t, yard, result, &plan)
	for _, cr := range result.Cuts {
		if cr.Status == "infeasible" {
			t.Fatalf("强制冲突场景不可行: %v", cr.Warnings)
		}
	}
	repairUsed := false
	for _, cr := range result.Cuts {
		for _, cmd := range cr.Commands {
			if cmd.HoldSec > 0.05 || cmd.BrakeLevel > 0.85 {
				repairUsed = true
			}
		}
	}
	if !repairUsed {
		t.Fatal("强制冲突下应触发停车等待或高强度制动")
	}
}

// ---- helpers ----

func findCut(cuts []domain.Cut, id string) domain.Cut {
	for _, c := range cuts {
		if c.ID == id {
			return c
		}
	}
	return domain.Cut{}
}

// isFirstOnEmptyTrack 判断该钩是否为某条初始空线股道的首钩。
func isFirstOnEmptyTrack(cuts []domain.Cut, cut domain.Cut, yard *domain.Yard) bool {
	if yard.Tracks[cut.TrackID].DefaultOccupied > 0 || cut.Coupling > 0 {
		return false
	}
	for _, earlier := range cuts {
		if earlier.ID == cut.ID {
			break
		}
		if earlier.TrackID == cut.TrackID {
			return false
		}
	}
	return true
}

func checkSwitchHeadway(t *testing.T, yard *domain.Yard, r domain.PlanResult, plan *domain.Plan) {
	t.Helper()
	last := map[string]domain.SwitchPass{}
	lastTrack := map[string]string{}
	for _, cr := range r.Cuts {
		cut := findCut(plan.Cuts, cr.CutID)
		for _, sp := range cr.SwitchPass {
			if prev, ok := last[sp.SwitchID]; ok && lastTrack[sp.SwitchID] != cut.TrackID {
				sw := yard.Switches[sp.SwitchID]
				need := prev.ClearGlobal + sw.ThrowSec + yard.Params.HeadwayMarginSec
				if sp.ArriveGlobal < need-0.05 {
					t.Fatalf("道岔 %s：车组 %s 到达 %.2fs 早于允许时刻 %.2fs",
						sp.SwitchID, cr.CutID, sp.ArriveGlobal, need)
				}
			}
			last[sp.SwitchID] = sp
			lastTrack[sp.SwitchID] = cut.TrackID
		}
	}
}
