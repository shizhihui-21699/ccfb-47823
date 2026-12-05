package physics

import (
	"math"

	"humpspeed/internal/domain"
)

// EventKind 仿真事件类型。
type EventKind string

const (
	EvSegmentEnter EventKind = "seg_enter" // 进入特征区段（减速器/道岔）
	EvRetarderExit EventKind = "retarder_exit"
	EvHold         EventKind = "hold"  // 减速器前停车等待
	EvStall        EventKind = "stall" // 途停
	EvEnd          EventKind = "end"   // 到达进路末端
	EvTarget       EventKind = "target"
)

// Event 车组前端到达某里程的时刻事件。
type Event struct {
	T     float64   `json:"tSec"`
	SM    float64   `json:"sM"`
	V     float64   `json:"vMps"`
	Kind  EventKind `json:"kind"`
	RefID string    `json:"refId,omitempty"` // 减速器/道岔 ID
}

// Command 减速器控制指令（控制层下发给仿真器）。
type Command struct {
	ExitSpeed float64 // 目标出口速度 m/s
	HoldSec   float64 // 进入减速器前的停车等待时间 s
}

// Result 一次溜放仿真的完整轨迹。
type Result struct {
	Events  []Event `json:"events"`
	FinalV  float64 `json:"finalVMps"`
	FinalS  float64 `json:"finalSM"` // 停车/终止位置（车组前端里程）
	TotalT  float64 `json:"totalTSec"`
	Stalled bool    `json:"stalled"`
	StallS  float64 `json:"stallSM"`
}

// TimeAt 线性插值求车组前端到达里程 s 的时刻；s 超出轨迹时返回末端时刻。
func (r Result) TimeAt(s float64) float64 {
	if len(r.Events) == 0 {
		return r.TotalT
	}
	if s <= r.Events[0].SM {
		return r.Events[0].T
	}
	for i := 1; i < len(r.Events); i++ {
		if r.Events[i].SM >= s-1e-9 {
			e0, e1 := r.Events[i-1], r.Events[i]
			ds := e1.SM - e0.SM
			if ds < 1e-12 {
				return e1.T
			}
			k := (s - e0.SM) / ds
			return e0.T + k*(e1.T-e0.T)
		}
	}
	return r.TotalT
}

// SpeedAt 插值求前端在里程 s 处的速度。
func (r Result) SpeedAt(s float64) float64 {
	if len(r.Events) == 0 {
		return r.FinalV
	}
	if s <= r.Events[0].SM {
		return r.Events[0].V
	}
	for i := 1; i < len(r.Events); i++ {
		if r.Events[i].SM >= s-1e-9 {
			e0, e1 := r.Events[i-1], r.Events[i]
			ds := e1.SM - e0.SM
			if ds < 1e-12 {
				return e1.V
			}
			return e0.V + (s-e0.SM)/ds*(e1.V-e0.V)
		}
	}
	return r.FinalV
}

// Simulate 对一个车组沿展开进路做完整溜放仿真。
//   segs    展开后的等参数区段
//   g       车组阻力对象
//   env     环境条件（风速、峰顶速度、气温已并入 g）
//   p       站场参数
//   cmds    各减速器指令（key=减速器 ID）；未给出指令的减速器按缓解（无制动）处理
//   windCos 进路方向与风向夹角余弦
//   stopAtM 仿真终止里程（车组前端到达即停），<=0 表示跑到进路末端/途停
func Simulate(segs []Segment, g Group, env domain.EnvCond, p domain.YardParams,
	cmds map[string]Command, windCos, stopAtM float64) Result {

	res := Result{}
	v := env.CrestSpeed
	if v <= 0 {
		v = p.DefaultCrestSpeed
	}
	s, t := 0.0, 0.0
	step := p.SimStepM
	if step <= 0 {
		step = 0.5
	}
	emit := func(kind EventKind, ref string) {
		res.Events = append(res.Events, Event{T: t, SM: s, V: v, Kind: kind, RefID: ref})
	}
	accel := func(vv float64, seg *Segment, brake float64) float64 {
		return g.Acceleration(vv, seg.Grade, brake, seg.CurveR, seg.SwitchResist,
			env.WindSpeed, windCos, p)
	}

	for si := range segs {
		seg := &segs[si]
		if stopAtM > 0 && s >= stopAtM {
			emit(EvTarget, "")
			res.FinalV, res.FinalS, res.TotalT = v, s, t
			return res
		}
		if seg.RetarderID != "" {
			emit(EvSegmentEnter, seg.RetarderID)
			// 延时（停车等待）：在减速器入口处原地消耗 HoldSec
			if hold := cmds[seg.RetarderID].HoldSec; hold > 0 {
				t += hold
				emit(EvHold, seg.RetarderID)
			}
		}
		if seg.SwitchID != "" {
			emit(EvSegmentEnter, seg.SwitchID)
		}

		// 制动策略：仅当入口速度高于指令出口速度时才投入全制动，
		// 降到指令出口速度即缓解；入口已低于目标则全程缓解，不得凭空加速。
		braking := false
		if seg.RetarderID != "" {
			if cmd, ok := cmds[seg.RetarderID]; ok && v > cmd.ExitSpeed {
				braking = true
			}
		}

		segEnd := seg.ToM
		if stopAtM > 0 && segEnd > stopAtM {
			segEnd = stopAtM
		}
		for s < segEnd-1e-9 {
			dx := math.Min(step, segEnd-s)
			brake := 0.0
			if braking {
				brake = seg.BrakeMax
			}
			// 中点法：v²' = 2a(s,v)，先用显式半步估计中点速度
			a0 := accel(v, seg, brake)
			vHalf2 := v*v + a0*dx
			vHalf := math.Sqrt(math.Max(vHalf2, 1e-6))
			aMid := accel(vHalf, seg, brake)
			v2new := v*v + 2*aMid*dx
			if v2new <= 0 {
				// 途停：按动能耗尽折算实际走行距离
				if aMid < 0 {
					s += v * v / (-2 * aMid)
				}
				res.Stalled, res.StallS = true, s
				emit(EvStall, seg.RetarderID)
				res.FinalV, res.FinalS, res.TotalT = 0, s, t
				return res
			}
			vNew := math.Sqrt(v2new)
			dt := 2 * dx / (v + vNew) // 梯形平均速度求时间
			s += dx
			t += dt

			// 减速器缓解判定
			if braking {
				cmd := cmds[seg.RetarderID]
				switch {
				case vNew <= cmd.ExitSpeed+1e-6:
					v = cmd.ExitSpeed // 钳制到指令出口速度
					braking = false
				case seg.VMinExit > 0 && vNew < seg.VMinExit:
					v = seg.VMinExit // 最低缓解速度保护，防止压停在减速器上
					braking = false
				default:
					v = vNew
				}
			} else {
				v = vNew
			}
		}
		if seg.RetarderID != "" {
			emit(EvRetarderExit, seg.RetarderID)
		}
	}

	emit(EvEnd, "")
	res.FinalV, res.FinalS, res.TotalT = v, s, t
	return res
}

// Bisect 通用二分求根：求 x∈[lo,hi] 使 f(x)=target。
// f 须单调（增或减均可，自动识别）。found=false 表示区间内无根，
// 此时返回越界方向的端点，供调用方判定需要更高还是更低速度。
func Bisect(lo, hi, tol, target float64, f func(float64) float64) (x float64, found bool) {
	flo, fhi := f(lo), f(hi)
	increasing := fhi >= flo
	within := func() bool {
		if increasing {
			return target >= flo && target <= fhi
		}
		return target <= flo && target >= fhi
	}
	if !within() {
		if increasing {
			if target < flo {
				return lo, false
			}
			return hi, false
		}
		if target > flo {
			return lo, false
		}
		return hi, false
	}
	for i := 0; i < 60; i++ {
		mid := (lo + hi) / 2
		fm := f(mid)
		if math.Abs(fm-target) <= tol {
			return mid, true
		}
		if increasing == (fm < target) {
			lo = mid
		} else {
			hi = mid
		}
	}
	return (lo + hi) / 2, true
}
