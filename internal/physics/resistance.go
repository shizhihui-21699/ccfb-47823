// Package physics 实现驼峰溜放的运动学：单位阻力模型、进路分段展开、
// 定步长运动积分与通用二分求根工具。
package physics

import (
	"humpspeed/internal/domain"
)

// Group 运行时车组：由一钩的车辆明细聚合而成的阻力计算对象。
type Group struct {
	MassT      float64 // 总重 t
	LengthM    float64 // 车组全长（含钩缓）m
	N          int     // 车辆数
	FrontArea  float64 // 有效迎风面积 m²
	// 质量加权后的基本阻力系数（空/重经验公式之间按平均载重比插值）
	A, B, C   float64
	TempFactor float64 // 气温修正乘子
}

// DefaultParams 返回带工程默认值的站场参数。
// 经验取值说明：
//   - 基本阻力系数取自滚动轴承四轴货车常用经验式量级，空车阻力显著大于重车
//     （单位阻力按车重归一化，空车轴承/轨道阻力占比高）；
//   - 空气阻力系数 k≈0.07（Cd≈0.9、ρ≈1.225 kg/m³ 时 Cdρ/2≈0.55，
//     再除以 g≈9.81 得 0.056，取 0.07 含车体外形修正）；
//   - 低温阻力：基准 10℃，每低 1℃ 基本阻力乘子 +0.6%（润滑脂黏度增大）。
func DefaultParams() domain.YardParams {
	return domain.YardParams{
		Gravity:               9.81,
		RotFactor:             1.03,
		AirCoef:               0.07,
		AirAreaLong:           0.10,
		SwitchResistDefault:   15.0,
		TempRefC:              10.0,
		TempCoef:              0.006,
		HeadwayMarginSec:      1.0,
		DefaultCrestSpeed:     1.4,
		SwitchEntrySpeedLimit: 6.0,
		CouplingBandMin:       1.0,
		CouplingBandMax:       1.8,
		EmptyLineResidual:     0.5,
		StallSpeedEps:         0.3,
		SimStepM:              0.5,
	}
}

// DefaultCarSpecs 内置车型参数（可被站场配置覆盖）。
func DefaultCarSpecs() map[domain.CarType]domain.CarSpec {
	return map[domain.CarType]domain.CarSpec{
		domain.CarC70: {
			Type: domain.CarC70, EmptyMass: 23.8, LoadCap: 70.0, Length: 13.976, FrontArea: 9.0,
			// 空车：低速阻力高；重车：整体单位阻力明显降低
			ResistEmpty: [3]float64{1.40, 0.040, 0.0009},
			ResistFull:  [3]float64{0.70, 0.020, 0.0005},
		},
		domain.CarP70: {
			Type: domain.CarP70, EmptyMass: 27.5, LoadCap: 70.0, Length: 16.366, FrontArea: 10.5,
			ResistEmpty: [3]float64{1.55, 0.045, 0.0010},
			ResistFull:  [3]float64{0.78, 0.022, 0.0006},
		},
	}
}

// TempFactor 基本阻力的气温修正乘子（低温增大，且不低于 1）。
func TempFactor(tempC, refC, coef float64) float64 {
	f := 1.0 + coef*(refC-tempC)
	if f < 1.0 {
		f = 1.0
	}
	return f
}

// BuildGroup 按调车计划的一钩聚合运行时车组。
func BuildGroup(cut domain.Cut, specs map[domain.CarType]domain.CarSpec, p domain.YardParams) Group {
	g := Group{N: len(cut.Cars)}
	var mass, length, area float64
	var wa, wb, wc float64
	for _, car := range cut.Cars {
		spec, ok := specs[car.Type]
		if !ok { // 配置缺失时退化为 C70，避免除零
			spec = specs[domain.CarC70]
		}
		mass += car.MassT
		length += spec.Length
		// 基本阻力按载重比在空/重经验式间线性插值，再按质量加权
		ratio := 0.0
		if spec.LoadCap > 0 {
			load := car.MassT - spec.EmptyMass
			ratio = load / spec.LoadCap
			if ratio < 0 {
				ratio = 0
			} else if ratio > 1 {
				ratio = 1
			}
		}
		a := spec.ResistEmpty[0] + ratio*(spec.ResistFull[0]-spec.ResistEmpty[0])
		b := spec.ResistEmpty[1] + ratio*(spec.ResistFull[1]-spec.ResistEmpty[1])
		c := spec.ResistEmpty[2] + ratio*(spec.ResistFull[2]-spec.ResistEmpty[2])
		wa += a * car.MassT
		wb += b * car.MassT
		wc += c * car.MassT
	}
	g.MassT = mass
	g.LengthM = length
	if mass > 0 {
		g.A, g.B, g.C = wa/mass, wb/mass, wc/mass
	}
	// 迎风面积：第一节全投影，后续每节按折减系数递增加（车体互相遮挡）
	first := true
	for _, car := range cut.Cars {
		spec := specs[car.Type]
		if first {
			area += spec.FrontArea
			first = false
		} else {
			area += spec.FrontArea * p.AirAreaLong
		}
	}
	g.FrontArea = area
	g.TempFactor = 1.0 // 默认无气温修正；由 SetTemp 按环境气温写入
	return g
}

// SetTemp 写入环境气温修正。
func (g *Group) SetTemp(tempC float64, p domain.YardParams) {
	g.TempFactor = TempFactor(tempC, p.TempRefC, p.TempCoef)
}

// BasicResist 基本单位阻力 N/kN，v 为车组速度 m/s（内部转 km/h 套经验式）。
func (g Group) BasicResist(v float64) float64 {
	vk := v * 3.6
	return g.TempFactor * (g.A + g.B*vk + g.C*vk*vk)
}

// AirResist 空气（风）单位阻力 N/kN。
// vRel 为相对风速 m/s（逆风为正）；仅相对风迎面时产生正阻力。
func (g Group) AirResist(v, windSpeed, windCos, airCoef float64) float64 {
	vRel := v + windSpeed*windCos
	if vRel <= 0 {
		return 0
	}
	// k*A/m * vRel^2 ：m 以吨计，乘 1000 后与 N/kN 量纲一致
	return airCoef * g.FrontArea / g.MassT * vRel * vRel
}

// TotalResist 汇总单位阻力 N/kN（不含坡度与减速器制动力）。
//   curveR  当前位置曲线半径（0=直线）；switchResist 当前道岔附加阻力；
func (g Group) TotalResist(v, windSpeed, windCos, airCoef, curveR, switchResist float64, p domain.YardParams) float64 {
	w := g.BasicResist(v)
	w += g.AirResist(v, windSpeed, windCos, airCoef)
	if curveR > 0 {
		w += 700.0 / curveR // 曲线附加阻力 w曲 = 700/R
	}
	w += switchResist
	return w
}

// Acceleration 沿进路方向的加速度 m/s²。
// gradePermil 当前坡度（下坡正）；brake 减速器单位制动力 N/kN（无制动为 0）。
func (g Group) Acceleration(v, gradePermil, brake, curveR, switchResist, windSpeed, windCos float64, p domain.YardParams) float64 {
	w := g.TotalResist(v, windSpeed, windCos, p.AirCoef, curveR, switchResist, p)
	// 单位合力（N/kN）：坡度推力 - 阻力 - 制动力
	unitForce := gradePermil - w - brake
	return p.Gravity / (1000.0 * p.RotFactor) * unitForce
}
