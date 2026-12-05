package control

import (
	"fmt"
	"math"
	"sort"
	"strings"

	"humpspeed/internal/domain"
	"humpspeed/internal/physics"
)

// Segment 复用物理层的展开区段。
type Segment = physics.Segment

// switchState 道岔占用状态（按最近一次使用该道岔的车组维护）。
type switchState struct {
	lastCut      string
	lastToTrack  string
	clearGlobalT float64 // 上一钩尾部出清转换段的全局时刻
	used         bool
}

// trackState 调车线占用状态。
type trackState struct {
	occupiedM float64 // 停留车距入口距离，m；0=空线
	lastEntry float64 // 上一钩前端到达入口的全局时刻，s
}

// Planner 整列解体调速求解器。
type Planner struct {
	yard     *domain.Yard
	params   domain.YardParams
	groups   map[string]physics.Group // cutID -> 聚合车组
	segCache map[string][]Segment     // trackID -> 展开进路
	sw       map[string]*switchState
	tk       map[string]*trackState
}

// NewPlanner 构造求解器并预展开全部进路。
func NewPlanner(yard *domain.Yard) *Planner {
	pl := &Planner{
		yard:     yard,
		params:   yard.Params,
		groups:   map[string]physics.Group{},
		segCache: map[string][]Segment{},
		sw:       map[string]*switchState{},
		tk:       map[string]*trackState{},
	}
	for id := range yard.Switches {
		pl.sw[id] = &switchState{}
	}
	pl.tk = map[string]*trackState{}
	for id, tr := range yard.Tracks {
		pl.tk[id] = &trackState{occupiedM: tr.DefaultOccupied}
	}
	for trackID, route := range yard.Routes {
		pl.segCache[trackID] = physics.ExpandRoute(route, yard)
	}
	return pl
}

// Solve 对整列调车计划求解各减速器出口速度。
func (pl *Planner) Solve(plan domain.Plan) domain.PlanResult {
	out := domain.PlanResult{PlanName: plan.Name, Warnings: []string{}}
	releaseClock := 0.0 // 峰顶摘钩时刻累计（首钩为 0）

	for idx := range plan.Cuts {
		cut := plan.Cuts[idx]
		route := pl.yard.Routes[cut.TrackID]
		segs := pl.segCache[cut.TrackID]

		g := physics.BuildGroup(cut, pl.yard.CarSpecs, pl.params)
		g.SetTemp(plan.Env.TempC, pl.params)
		pl.groups[cut.ID] = g

		env := plan.Env
		if env.CrestSpeed <= 0 {
			env.CrestSpeed = pl.params.DefaultCrestSpeed
		}

		// 峰顶按推送速度逐钩释放，钩间隔 = 上一钩车组长度 / 推送速度
		releaseT := releaseClock
		if idx > 0 {
			pg := pl.groups[plan.Cuts[idx-1].ID]
			releaseClock += pg.LengthM / env.CrestSpeed
			releaseT = releaseClock
		}

		cr := pl.solveCut(cut, route, segs, g, env, releaseT)
		out.Cuts = append(out.Cuts, cr)

		// 更新道岔/股道占用（时刻均为全局时刻）
		for _, sp := range cr.SwitchPass {
			st := pl.sw[sp.SwitchID]
			st.lastCut = cut.ID
			st.lastToTrack = cut.TrackID
			st.clearGlobalT = sp.ClearGlobal
			st.used = true
		}
		if tst := pl.tk[cut.TrackID]; tst != nil {
			final := physics.Simulate(segs, g, env, pl.params, pl.lastCmds(cr, route), route.WindCos, 0)
			tst.lastEntry = releaseT + final.TimeAt(pl.trackEntryM(route))
			if tst.occupiedM <= 0 {
				tst.occupiedM = g.LengthM
			} else {
				tst.occupiedM += g.LengthM
			}
		}
	}

	if n := len(out.Cuts); n > 0 {
		last := out.Cuts[n-1]
		if len(last.SwitchPass) > 0 {
			out.TotalTimeSec = last.SwitchPass[len(last.SwitchPass)-1].ClearGlobal
		}
		out.AvgHeadwaySec = out.TotalTimeSec / float64(n)
	}
	for _, c := range out.Cuts {
		for _, w := range c.Warnings {
			out.Warnings = append(out.Warnings, fmt.Sprintf("[%s] %s", c.CutID, w))
		}
	}
	return out
}

// lastCmds 从结果报文重建仿真指令映射（用于占用状态复算）。
func (pl *Planner) lastCmds(cr domain.CutResult, route domain.TrackRoute) map[string]physics.Command {
	m := map[string]physics.Command{}
	for _, c := range cr.Commands {
		m[c.RetarderID] = physics.Command{ExitSpeed: c.ExitSpeed, HoldSec: c.HoldSec}
	}
	return m
}

// solveCut 单钩求解：目的打靶 → 间隔约束检查与修复迭代 → 结果落地。
func (pl *Planner) solveCut(cut domain.Cut, route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, releaseT float64) domain.CutResult {

	cr := domain.CutResult{
		CutID: cut.ID, TrackID: cut.TrackID, Status: "ok",
		Commands: []domain.RetarderCommand{}, SwitchPass: []domain.SwitchPass{},
		Warnings: []string{}, StopDistance: -1,
	}
	band := pl.bandOf(cut)
	targetM := pl.targetGlobalM(cut, route)
	purposeID := route.Retarders[len(route.Retarders)-1]

	// 初始指令：上游减速器缓解（高位目标，自然速度低于目标时仿真器自动缓解）
	cmds := map[string]physics.Command{}
	for _, rid := range route.Retarders {
		cmds[rid] = physics.Command{ExitSpeed: pl.params.SwitchEntrySpeedLimit}
	}
	// 目的制动打靶（上游缓解条件下）
	aim := AimPurpose(segs, g, env, pl.params, route, pl.yard, cmds, targetM, band)
	cmds[purposeID] = physics.Command{ExitSpeed: aim.ExitSpeed}
	if aim.Warning != "" {
		cr.Warnings = append(cr.Warnings, aim.Warning)
	}

	// 间隔约束检查 + 修复迭代；每次修复后重新打靶，保证连挂质量不被破坏
	const maxIter = 12
	for iter := 0; iter < maxIter; iter++ {
		res := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, 0)
		viol := pl.evaluate(cut, route, g, res, releaseT)
		if viol == nil {
			break
		}
		if !pl.repair(viol, route, segs, g, env, cmds, releaseT) {
			cr.Warnings = append(cr.Warnings, viol.Error())
			cr.Status = "infeasible"
			break
		}
		// 上游速度剖面已变，重新目的打靶
		upstream := map[string]physics.Command{}
		for _, rid := range route.Retarders {
			if rid != purposeID {
				upstream[rid] = cmds[rid]
			}
		}
		aim2 := AimPurpose(segs, g, env, pl.params, route, pl.yard, upstream, targetM, band)
		cmds[purposeID] = physics.Command{ExitSpeed: aim2.ExitSpeed, HoldSec: cmds[purposeID].HoldSec}
		if aim2.Warning != "" && !containsWarn(cr.Warnings, aim2.Warning) {
			cr.Warnings = append(cr.Warnings, aim2.Warning)
		}
	}

	// 目的制动位能力不足时，请求上游制动位分担：压低 R2 出口速度后重新打靶，
	// 直到达标或上游也达到物理最低出口速度
	pl.sharePurposeBrake(route, segs, g, env, cmds, targetM, band, &cr)

	// 最终仿真落地（完整轨迹用于道岔时刻；截断轨迹用于连挂/途停判定）
	final := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, 0)
	trunc := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, targetM)
	cr.Commands = pl.materialize(route, cmds, segs, g, env)
	cr.SwitchPass = pl.switchPasses(route, g, final, releaseT)
	cr.CouplingSpeed, cr.StopDistance = pl.finalState(route, segs, g, env, cmds, targetM)
	if trunc.Stalled {
		if cr.Status == "ok" {
			cr.Status = "warning"
		}
		cr.Warnings = append(cr.Warnings,
			fmt.Sprintf("车组在距调车线入口 %.0f m 处途停，需机车顶送", cr.StopDistance))
	}
	if len(cr.Warnings) > 0 && cr.Status == "ok" {
		cr.Status = "warning"
	}
	return cr
}

func containsWarn(ws []string, w string) bool {
	for _, x := range ws {
		if x == w {
			return true
		}
	}
	return false
}

// violation 描述一处间隔/限速冲突。
type violation struct {
	switchID string
	kind     string // headway / speed_limit / track_gap
	needT    float64
	actualT  float64
	atM      float64
	detail   string
}

func (v *violation) Error() string {
	if v.detail != "" {
		return v.detail
	}
	return fmt.Sprintf("道岔 %s 间隔不足：需要 %.2fs 实际 %.2fs", v.switchID, v.needT, v.actualT)
}

// evaluate 用当前指令的仿真轨迹逐条检查道岔间隔、限速与同线入口间隔。
func (pl *Planner) evaluate(cut domain.Cut, route domain.TrackRoute, g physics.Group,
	res physics.Result, releaseT float64) *violation {

	for _, sid := range route.SwitchIDs {
		sw := pl.yard.Switches[sid]
		arrive := releaseT + res.TimeAt(sw.AtM)
		st := pl.sw[sid]
		if st.used && st.lastToTrack != cut.TrackID {
			need := st.clearGlobalT + sw.ThrowSec + pl.params.HeadwayMarginSec
			if arrive < need-1e-6 {
				return &violation{
					switchID: sid, kind: "headway",
					needT: need, actualT: arrive, atM: sw.AtM,
					detail: fmt.Sprintf("道岔 %s 需在 %.2fs 后到达（前钩出清 %.2fs + 转换 %.2fs + 裕量 %.2fs），实际 %.2fs",
						sid, need, st.clearGlobalT, sw.ThrowSec, pl.params.HeadwayMarginSec, arrive),
				}
			}
		}
		if vEntry := res.SpeedAt(sw.AtM - sw.LengthM/2); vEntry > pl.params.SwitchEntrySpeedLimit+1e-6 {
			return &violation{
				switchID: sid, kind: "speed_limit", atM: sw.AtM,
				detail: fmt.Sprintf("道岔 %s 入口速度 %.2f m/s 超过限速 %.2f",
					sid, vEntry, pl.params.SwitchEntrySpeedLimit),
			}
		}
	}

	if tst := pl.tk[cut.TrackID]; tst != nil && tst.lastEntry > 0 {
		entryT := releaseT + res.TimeAt(pl.trackEntryM(route))
		if entryT < tst.lastEntry-1e-6 {
			return &violation{
				kind: "track_gap", atM: pl.trackEntryM(route),
				detail: fmt.Sprintf("调车线 %s 入口间隔倒挂：本钩 %.2fs 早于上一钩入口 %.2fs",
					cut.TrackID, entryT, tst.lastEntry),
			}
		}
	}
	return nil
}

// repair 在最近的上游减速器处修复冲突：优先延时，再压出口速度。
func (pl *Planner) repair(v *violation, route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, cmds map[string]physics.Command,
	releaseT float64) bool {

	upstream := pl.upstreamRetarder(route, v.atM)
	if upstream == "" {
		return false
	}
	r := pl.yard.Retarders[upstream]

	if v.kind == "headway" {
		res := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, 0)
		arrive := releaseT + res.TimeAt(pl.yard.Switches[v.switchID].AtM)
		// 额外加 0.2s 迭代缓冲，吸收积分步长与多次仿真间的轨迹抖动
		delta := v.needT - arrive + 0.2
		cmd := cmds[upstream]

		// 策略一：减速器前停车等待（不改变速度剖面，不影响连挂质量，优先）
		if cmd.HoldSec+delta <= 30 && delta > 0 {
			cmd.HoldSec += delta
			cmds[upstream] = cmd
			return true
		}
		// 策略二：压低出口速度，靠延长走行时间拉开间隔
		lo := math.Max(r.VMinExit, 0.5)
		if cmd.ExitSpeed <= lo+0.05 {
			return false
		}
		targetArrive := v.needT + 0.2 // 同样留迭代缓冲
		newExit, _ := physics.Bisect(lo, cmd.ExitSpeed, 0.02, targetArrive, func(x float64) float64 {
			tmp := cloneCmds(cmds)
			c := cmd
			c.ExitSpeed = x
			tmp[upstream] = c
			rr := physics.Simulate(segs, g, env, pl.params, tmp, route.WindCos, 0)
			return releaseT + rr.TimeAt(pl.yard.Switches[v.switchID].AtM)
		})
		cmd.ExitSpeed = math.Max(newExit, lo)
		cmds[upstream] = cmd
		return true
	}

	if v.kind == "speed_limit" {
		cmd := cmds[upstream]
		cmd.ExitSpeed = math.Min(cmd.ExitSpeed, pl.params.SwitchEntrySpeedLimit)
		if cmd.ExitSpeed < math.Max(r.VMinExit, 0.5) {
			return false
		}
		cmds[upstream] = cmd
		return true
	}

	if v.kind == "track_gap" {
		purposeID := route.Retarders[len(route.Retarders)-1]
		cmd := cmds[purposeID]
		res := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, 0)
		entryT := releaseT + res.TimeAt(pl.trackEntryM(route))
		delta := pl.tk[route.TrackID].lastEntry - entryT
		cmd.HoldSec += delta + 0.5
		cmds[purposeID] = cmd
		return true
	}
	return false
}

// upstreamRetarder 找里程 atM 上游最近的减速器 ID。
func (pl *Planner) upstreamRetarder(route domain.TrackRoute, atM float64) string {
	best := ""
	bestFrom := math.Inf(-1)
	for _, rid := range route.Retarders {
		r := pl.yard.Retarders[rid]
		if r.ToM <= atM+1e-6 && r.FromM > bestFrom {
			best, bestFrom = rid, r.FromM
		}
	}
	return best
}

// trackEntryM 调车线入口的全局里程。
func (pl *Planner) trackEntryM(route domain.TrackRoute) float64 {
	return pl.yard.Tracks[route.TrackID].EntryAtM
}

// targetGlobalM 停留车位置的全局里程 = 入口里程 + 停留车距入口距离。
func (pl *Planner) targetGlobalM(cut domain.Cut, route domain.TrackRoute) float64 {
	if cut.Coupling > 0 {
		return pl.trackEntryM(route) + cut.Coupling
	}
	if tst := pl.tk[cut.TrackID]; tst != nil && tst.occupiedM > 0 {
		return pl.trackEntryM(route) + tst.occupiedM
	}
	return 0 // 空线
}

// bandOf 取车组连挂速度带。
func (pl *Planner) bandOf(cut domain.Cut) [2]float64 {
	lo, hi := CouplingBand(cut, pl.params)
	return [2]float64{lo, hi}
}

// switchPasses 从仿真轨迹提取各道岔到达/出清时刻。
// 出清 = 车组尾部离开转换段末端，对应前端里程 = 道岔转换段末端 + 车组长度。
func (pl *Planner) switchPasses(route domain.TrackRoute, g physics.Group,
	res physics.Result, releaseT float64) []domain.SwitchPass {
	var out []domain.SwitchPass
	for _, sid := range route.SwitchIDs {
		sw := pl.yard.Switches[sid]
		arrive := releaseT + res.TimeAt(sw.AtM)
		clearM := sw.AtM + sw.LengthM/2 + g.LengthM
		clear := releaseT + res.TimeAt(clearM)
		out = append(out, domain.SwitchPass{
			SwitchID: sid, ArriveGlobal: round2(arrive), ClearGlobal: round2(clear),
		})
	}
	return out
}

// materialize 把内部指令转为对外报文（含制动等级估算）。
func (pl *Planner) materialize(route domain.TrackRoute, cmds map[string]physics.Command,
	segs []Segment, g physics.Group, env domain.EnvCond) []domain.RetarderCommand {
	var out []domain.RetarderCommand
	for _, rid := range route.Retarders {
		cmd := cmds[rid]
		natural := pl.naturalExit(rid, route, segs, g, env, cmds)
		fullBrake := pl.fullBrakeExit(rid, route, segs, g, env, cmds)
		// 制动等级：所需速度降落占全制动可提供降落的比例
		level := 0.0
		if drop := natural - cmd.ExitSpeed; drop > 0.05 {
			capacity := natural - fullBrake
			if capacity > 0.05 {
				level = math.Min(1, drop/capacity)
			} else {
				level = 1 // 全制动仍降不下来，报最大等级交由告警机制提示
			}
		}
		note := ""
		if cmd.HoldSec > 0 {
			note = fmt.Sprintf("前钩占用道岔，停车等待 %.1fs", cmd.HoldSec)
		}
		out = append(out, domain.RetarderCommand{
			RetarderID: rid,
			ExitSpeed:  round2(cmd.ExitSpeed),
			BrakeLevel: round3(level),
			HoldSec:    round2(cmd.HoldSec),
			Note:       note,
		})
	}
	sort.SliceStable(out, func(i, j int) bool {
		return pl.yard.Retarders[out[i].RetarderID].FromM < pl.yard.Retarders[out[j].RetarderID].FromM
	})
	return out
}

// naturalExit 该减速器缓解条件下的自然出口速度（用于制动等级估算）。
func (pl *Planner) naturalExit(rid string, route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, cmds map[string]physics.Command) float64 {
	tmp := cloneCmds(cmds)
	delete(tmp, rid)
	res := physics.Simulate(segs, g, env, pl.params, tmp, route.WindCos, 0)
	return res.SpeedAt(pl.yard.Retarders[rid].ToM)
}

// fullBrakeExit 该减速器以最低缓解速度为目标（即最大可用制动强度）时的出口速度。
func (pl *Planner) fullBrakeExit(rid string, route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, cmds map[string]physics.Command) float64 {
	tmp := cloneCmds(cmds)
	tmp[rid] = physics.Command{ExitSpeed: pl.yard.Retarders[rid].VMinExit}
	res := physics.Simulate(segs, g, env, pl.params, tmp, route.WindCos, 0)
	return res.SpeedAt(pl.yard.Retarders[rid].ToM)
}

// finalState 复算最终连挂速度与停车距离；在停留车位置截断仿真，
// 不允许车组"穿过"停留车继续溜行。
func (pl *Planner) finalState(route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, cmds map[string]physics.Command,
	targetM float64) (coupling, stopDist float64) {
	entryM := pl.trackEntryM(route)
	res := physics.Simulate(segs, g, env, pl.params, cmds, route.WindCos, targetM)
	if res.Stalled {
		return 0, math.Max(0, res.StallS-entryM)
	}
	if targetM > 0 {
		return round2(res.FinalV), -1
	}
	return round2(res.FinalV), -1 // 空线：末端余速
}

// sharePurposeBrake 目的制动位满能力仍超速连挂时，请求上游制动位分担制动：
// 自紧邻目的位的上游减速器起逐级压低出口速度，每压一次重新打靶，
// 直到达标或全部上游制动位均达到物理最低出口速度。
func (pl *Planner) sharePurposeBrake(route domain.TrackRoute, segs []Segment,
	g physics.Group, env domain.EnvCond, cmds map[string]physics.Command,
	targetM float64, band [2]float64, cr *domain.CutResult) {

	if targetM <= 0 || len(route.Retarders) < 2 {
		return
	}
	purposeID := route.Retarders[len(route.Retarders)-1]
	upstream := make([]string, 0, len(route.Retarders)-1)
	for _, rid := range route.Retarders[:len(route.Retarders)-1] {
		upstream = append(upstream, rid)
	}

	// 逐级尝试（从最靠近目的位的制动位开始）
	for k := len(upstream) - 1; k >= 0; k-- {
		rid := upstream[k]
		r := pl.yard.Retarders[rid]
		// 该制动位物理最低可达出口速度
		full := physics.Simulate(segs, g, env, pl.params,
			withCmd(cmds, rid, physics.Command{ExitSpeed: math.Max(r.VMinExit, 0.5)}),
			route.WindCos, r.ToM)
		floor := math.Max(full.SpeedAt(r.ToM), r.VMinExit)

		for step := 0; step < 20; step++ {
			upCmds := map[string]physics.Command{}
			for _, id := range route.Retarders {
				if id != purposeID {
					upCmds[id] = cmds[id]
				}
			}
			aim := AimPurpose(segs, g, env, pl.params, route, pl.yard, upCmds, targetM, band)
			cmds[purposeID] = physics.Command{ExitSpeed: aim.ExitSpeed, HoldSec: cmds[purposeID].HoldSec}
			if !aim.Overspeed {
				// 达标：清掉此前的能力不足告警
				cr.Warnings = removeWarn(cr.Warnings, "能力不足")
				return
			}
			cur := cmds[rid].ExitSpeed
			if cur <= floor+0.05 {
				break // 本制动位已到物理下限，换更上游的制动位
			}
			next := math.Max(floor, cur-0.5) // 每轮压 0.5 m/s
			c := cmds[rid]
			c.ExitSpeed = next
			cmds[rid] = c
		}
	}
	// 全部上游制动位用尽仍不达标：保留最新打靶告警
	upCmds := map[string]physics.Command{}
	for _, id := range route.Retarders {
		if id != purposeID {
			upCmds[id] = cmds[id]
		}
	}
	aim := AimPurpose(segs, g, env, pl.params, route, pl.yard, upCmds, targetM, band)
	cmds[purposeID] = physics.Command{ExitSpeed: aim.ExitSpeed, HoldSec: cmds[purposeID].HoldSec}
	if aim.Warning != "" {
		cr.Warnings = removeWarn(cr.Warnings, "能力不足")
		cr.Warnings = append(cr.Warnings, aim.Warning)
	}
}

func removeWarn(ws []string, substr string) []string {
	out := ws[:0]
	for _, w := range ws {
		if !strings.Contains(w, substr) {
			out = append(out, w)
		}
	}
	return out
}

func round2(x float64) float64 { return math.Round(x*100) / 100 }
func round3(x float64) float64 { return math.Round(x*1000) / 1000 }
