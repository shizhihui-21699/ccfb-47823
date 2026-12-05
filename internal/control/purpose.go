package control

import (
	"fmt"
	"math"

	"humpspeed/internal/domain"
	"humpspeed/internal/physics"
)

// AimResult 目的制动打靶结果。
type AimResult struct {
	ExitSpeed   float64 // 目的减速器目标出口速度 m/s（物理可达）
	ImpactSpeed float64 // 预测连挂速度（空线为末端余速）m/s
	MinFeasible float64 // 目的减速器全制动时的实际最低出口速度 m/s
	Stalled     bool    // 最优方案下是否途停
	Overspeed   bool    // 制动能力不足：最低可达出口速度仍超速连挂
	Underspeed  bool    // 最高出口速度仍途停/达不到目标
	Warning     string
}

// CouplingBand 返回该钩允许连挂速度带（货物类型可覆盖站场默认值）。
func CouplingBand(cut domain.Cut, p domain.YardParams) (lo, hi float64) {
	if cut.CouplingSpeedBand != nil {
		return cut.CouplingSpeedBand[0], cut.CouplingSpeedBand[1]
	}
	switch cut.Cars[0].Cargo {
	case domain.CargoFragile:
		return 0.8, 1.4
	case domain.CargoHazardous:
		return 0.6, 1.2
	case domain.CargoEmpty:
		return 1.2, 2.0
	default:
		return p.CouplingBandMin, p.CouplingBandMax
	}
}

// AimPurpose 目的制动打靶：反算目的减速器（进路上最后一个减速器）出口速度，
// 使车组在 targetM 处（全局里程，峰顶起算）以速度带中值连挂；
// targetM<=0 表示空线，目标为溜到进路末端并保留 EmptyLineResidual 余速。
//
//	upstreamCmds 上游减速器指令（间隔制动结果），决定进入目的制动位的速度
func AimPurpose(segs []Segment, g physics.Group, env domain.EnvCond, p domain.YardParams,
	route domain.TrackRoute, yard *domain.Yard, upstreamCmds map[string]physics.Command,
	targetM float64, band [2]float64) AimResult {

	rID := route.Retarders[len(route.Retarders)-1]
	r := yard.Retarders[rID]
	emptyLine := targetM <= 0
	stopAt := targetM
	targetV := 0.0
	if emptyLine {
		stopAt = segs[len(segs)-1].ToM
		targetV = p.EmptyLineResidual
	} else {
		targetV = (band[0] + band[1]) / 2
	}

	speedToImpact := func(exitV float64) (impactV float64, stalled bool) {
		cmds := cloneCmds(upstreamCmds)
		cmds[rID] = physics.Command{ExitSpeed: exitV}
		res := physics.Simulate(segs, g, env, p, cmds, route.WindCos, stopAt)
		if res.Stalled {
			return 0, true
		}
		return res.FinalV, false
	}

	// 物理可达的最低出口速度：指令压到 VMinExit 时全制动实测的出口速度
	// （减速器长度/制动力有限，指令值低于该下界时无法真正实现）
	minCmd := math.Max(r.VMinExit, 0.5)
	fullRes := physics.Simulate(segs, g, env, p,
		withCmd(upstreamCmds, rID, physics.Command{ExitSpeed: minCmd}),
		route.WindCos, r.ToM)
	minFeasible := math.Max(fullRes.SpeedAt(r.ToM), minCmd)

	hi := p.SwitchEntrySpeedLimit
	lo := minFeasible
	vLo, stallLo := speedToImpact(lo)
	vHi, stallHi := speedToImpact(hi)
	out := AimResult{ExitSpeed: lo, MinFeasible: minFeasible}

	if stallHi {
		// 最高出口速度仍途停——难行车或停留车过远，必须机力干预
		out.Underspeed = true
		out.ExitSpeed = hi
		out.Warning = fmt.Sprintf("目的制动位 %s：出口速度提至 %.2f m/s 仍途停，需机车顶送或缩短停留车距离", rID, hi)
		return out
	}
	if !emptyLine && !stallLo && vLo > band[1] {
		// 物理最低出口速度仍超速连挂：本制动位能力不足，需上游制动位分担
		out.Overspeed = true
		out.ExitSpeed = lo
		out.ImpactSpeed = vLo
		out.Warning = fmt.Sprintf("目的制动位 %s 能力不足：最低可达出口 %.2f m/s 仍以 %.2f m/s 连挂（允许上限 %.2f），需上游制动位分担",
			rID, lo, vLo, band[1])
		return out
	}
	if !emptyLine && !stallHi && vHi < band[0] {
		out.Underspeed = true
		out.ExitSpeed = hi
		out.ImpactSpeed = vHi
		out.Warning = fmt.Sprintf("目的制动位 %s：最高出口 %.2f m/s 下到达速度仅 %.2f m/s，低于连挂下限 %.2f",
			rID, hi, vHi, band[0])
		return out
	}

	// 正常二分。途停映射为随出口速度单调递增的负虚拟速度
	// （出口越低越早停车，虚拟值越小），使二分自动向高速侧移动。
	exit, _ := physics.Bisect(lo, hi, 0.02, targetV, func(x float64) float64 {
		v, stalled := speedToImpact(x)
		if stalled {
			return -100 + x // x∈[0.8,6] → 虚拟值∈[-99.2,-94]，严格单调
		}
		return v
	})
	impact, stalled := speedToImpact(exit)
	// 二分收敛点若仍途停（可行域边界就在途停临界点附近），抬升到首个不途停的速度
	if stalled {
		for k := 1; k <= 20; k++ {
			try := math.Min(hi, exit+float64(k)*0.25)
			v, s := speedToImpact(try)
			if !s {
				exit, impact = try, v
				break
			}
			if try >= hi {
				out.Underspeed = true
				out.Warning = fmt.Sprintf("目的制动位 %s：打靶区间内均途停，需机车顶送", rID)
				break
			}
		}
	}
	out.ExitSpeed = exit
	out.ImpactSpeed = impact
	out.Stalled = stalled
	return out
}

func cloneCmds(src map[string]physics.Command) map[string]physics.Command {
	dst := make(map[string]physics.Command, len(src)+1)
	for k, v := range src {
		dst[k] = v
	}
	return dst
}

func withCmd(base map[string]physics.Command, id string, c physics.Command) map[string]physics.Command {
	m := cloneCmds(base)
	m[id] = c
	return m
}
