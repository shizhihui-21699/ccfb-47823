package physics

import (
	"math"
	"testing"

	"humpspeed/internal/domain"
)

func flatRoute(grade float64, length float64) []Segment {
	return []Segment{{FromM: 0, ToM: length, Grade: grade}}
}

func env1() domain.EnvCond {
	return domain.EnvCond{CrestSpeed: 2.0, TempC: 10}
}

// 无阻力、无制动、无反坡的理想坡：v² 增量应等于 2*a*s（能量守恒）。
func TestSimulateEnergyConservation(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	g := BuildGroup(cut(93.8), specs, p)
	g.SetTemp(10, p)
	// 把阻力清零做理想校验：构造一个零阻力 Group
	ideal := g
	ideal.A, ideal.B, ideal.C, ideal.FrontArea = 0, 0, 0, 0

	segs := flatRoute(20, 200) // 20‰ 下坡 200m
	res := Simulate(segs, ideal, env1(), p, map[string]Command{}, 1, 0)
	if res.Stalled {
		t.Fatal("理想下坡不应途停")
	}
	a := p.Gravity / (1000 * p.RotFactor) * 20
	want := math.Sqrt(4 + 2*a*200)
	if math.Abs(res.FinalV-want)/want > 0.01 {
		t.Fatalf("末端速度 %.3f 偏离能量守恒值 %.3f", res.FinalV, want)
	}
}

// 反坡上车辆应在有限距离内途停，且停车位置可重复。
func TestSimulateStallOnUphill(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	g := BuildGroup(cut(23.8), specs, p) // 空车更易停
	g.SetTemp(10, p)
	segs := flatRoute(-3, 400)
	res := Simulate(segs, g, env1(), p, map[string]Command{}, 1, 0)
	if !res.Stalled {
		t.Fatalf("3‰ 反坡上应途停，实际跑到 %.0f m，末速 %.2f", res.FinalS, res.FinalV)
	}
	if res.StallS <= 0 || res.StallS > 400 {
		t.Fatalf("途停位置 %.1f 不合理", res.StallS)
	}
	// 时刻单调不减
	prevT := 0.0
	for _, e := range res.Events {
		if e.T < prevT-1e-9 {
			t.Fatal("事件时刻非单调")
		}
		prevT = e.T
	}
}

// 减速器指令应把出口速度钳制到目标值，且不允许低于 VMinExit。
func TestRetarderExitClamp(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	g := BuildGroup(cut(93.8), specs, p)
	g.SetTemp(10, p)
	segs := []Segment{
		{FromM: 0, ToM: 50, Grade: 25},
		{FromM: 50, ToM: 65, Grade: 25, RetarderID: "R", BrakeMax: 120, VMinExit: 1.0},
		{FromM: 65, ToM: 150, Grade: 10},
	}
	cmds := map[string]Command{"R": {ExitSpeed: 2.5}}
	res := Simulate(segs, g, env1(), p, cmds, 1, 0)
	exitV := res.SpeedAt(65)
	// 钳制受积分步长（0.5m）粒度限制，允许一个步长内的过冲
	if math.Abs(exitV-2.5) > 0.35 {
		t.Fatalf("减速器出口速度 %.2f 偏离目标 2.5", exitV)
	}
	// 过低的指令受 VMinExit 保护
	cmds = map[string]Command{"R": {ExitSpeed: 0.3}}
	res2 := Simulate(segs, g, env1(), p, cmds, 1, 0)
	if v := res2.SpeedAt(65); v < 0.95 {
		t.Fatalf("出口速度 %.2f 突破最低缓解速度 1.0", v)
	}
}

// 停车等待应整体后移后续事件时刻，且不改变速度剖面。
func TestHoldShiftsTimeline(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	g := BuildGroup(cut(93.8), specs, p)
	g.SetTemp(10, p)
	segs := []Segment{
		{FromM: 0, ToM: 50, Grade: 20},
		{FromM: 50, ToM: 62, Grade: 20, RetarderID: "R", BrakeMax: 100, VMinExit: 1},
		{FromM: 62, ToM: 200, Grade: 8},
	}
	base := Simulate(segs, g, env1(), p, map[string]Command{"R": {ExitSpeed: 4}}, 1, 0)
	hold := Simulate(segs, g, env1(), p, map[string]Command{"R": {ExitSpeed: 4, HoldSec: 5}}, 1, 0)
	if math.Abs(hold.TotalT-base.TotalT-5) > 0.1 {
		t.Fatalf("等待 5s 后总时刻应增加 5s，实际差 %.2f", hold.TotalT-base.TotalT)
	}
	if math.Abs(hold.FinalV-base.FinalV) > 0.05 {
		t.Fatal("等待不应改变末端速度剖面")
	}
}

func TestBisect(t *testing.T) {
	// f(x)=x² 在 [0,4] 求 f=9 → x=3
	x, found := Bisect(0, 4, 1e-6, 9, func(x float64) float64 { return x * x })
	if !found || math.Abs(x-3) > 1e-3 {
		t.Fatalf("二分结果 x=%.4f found=%v", x, found)
	}
	// 目标超出区间：返回越界端点并报告 found=false
	_, found = Bisect(0, 4, 1e-6, 100, func(x float64) float64 { return x * x })
	if found {
		t.Fatal("越界目标应返回 found=false")
	}
}
