package physics

import (
	"math"
	"sort"

	"humpspeed/internal/domain"
)

// Segment 进路展开后的等参数计算区段：区段内坡度、曲线、道岔阻力、
// 减速器制动力等均视为恒定，可直接做定步长积分。
type Segment struct {
	FromM, ToM    float64
	Grade         float64 // 坡度千分率（下坡正）
	CurveR        float64 // 曲线半径，0=直线
	SwitchResist  float64 // 道岔附加单位阻力 N/kN
	Brake         float64 // 减速器单位制动力 N/kN（0=无制动）
	BrakeMax      float64 // 该区段减速器最大制动力 N/kN
	VMinExit      float64 // 减速器最低出口速度 m/s
	RetarderID    string  // 所属减速器 ID（空串表示普通区段）
	SwitchID      string  // 所属道岔 ID（空串表示不在道岔转换段内）
}

// Length 区段长度。
func (s Segment) Length() float64 { return s.ToM - s.FromM }

// gradeAt 分段线性（实际为阶梯）查坡度。
func gradeAt(grades []domain.GradePoint, s float64) float64 {
	g := grades[0].Grade
	for _, pt := range grades {
		if pt.S <= s+1e-9 {
			g = pt.Grade
		} else {
			break
		}
	}
	return g
}

// ExpandRoute 把一条进路的坡度/曲线/道岔/减速器特征展开为等参数区段序列。
func ExpandRoute(route domain.TrackRoute, yard *domain.Yard) []Segment {
	// 收集所有断点（含 0 与进路末端）
	endM := 0.0
	for _, g := range route.Grades {
		if g.S > endM {
			endM = g.S
		}
	}
	breakpoints := map[float64]struct{}{0: {}, endM: {}}
	addBP := func(x float64) {
		breakpoints[math.Round(x*1000)/1000] = struct{}{}
	}
	for _, g := range route.Grades {
		addBP(g.S)
	}
	for _, c := range route.Curves {
		addBP(c.FromM)
		addBP(c.ToM)
	}
	for _, sid := range route.SwitchIDs {
		sw := yard.Switches[sid]
		addBP(sw.AtM - sw.LengthM/2)
		addBP(sw.AtM + sw.LengthM/2)
	}
	for _, rid := range route.Retarders {
		r := yard.Retarders[rid]
		addBP(r.FromM)
		addBP(r.ToM)
	}
	pts := make([]float64, 0, len(breakpoints))
	for x := range breakpoints {
		pts = append(pts, x)
	}
	sort.Float64s(pts)

	segs := make([]Segment, 0, len(pts)-1)
	for i := 0; i+1 < len(pts); i++ {
		from, to := pts[i], pts[i+1]
		if to-from < 1e-6 {
			continue
		}
		mid := (from + to) / 2
		seg := Segment{FromM: from, ToM: to, Grade: gradeAt(route.Grades, mid)}

		// 曲线：取覆盖中点的曲线，多条重叠时取最小半径
		for _, c := range route.Curves {
			if mid >= c.FromM-1e-9 && mid <= c.ToM+1e-9 && c.Radius > 0 {
				if seg.CurveR == 0 || c.Radius < seg.CurveR {
					seg.CurveR = c.Radius
				}
			}
		}
		// 道岔转换段阻力
		for _, sid := range route.SwitchIDs {
			sw := yard.Switches[sid]
			a := sw.AtM - sw.LengthM/2
			b := sw.AtM + sw.LengthM/2
			if mid >= a-1e-9 && mid <= b+1e-9 {
				res := sw.Resist
				if res <= 0 {
					res = yard.Params.SwitchResistDefault
				}
				seg.SwitchResist += res
				seg.SwitchID = sid
			}
		}
		// 减速器参数（制动等级由控制层在仿真时下发，这里只放能力约束）
		for _, rid := range route.Retarders {
			r := yard.Retarders[rid]
			if mid >= r.FromM-1e-9 && mid <= r.ToM+1e-9 {
				seg.RetarderID = rid
				seg.BrakeMax = r.BrakeMax
				seg.VMinExit = r.VMinExit
			}
		}
		segs = append(segs, seg)
	}
	return segs
}
