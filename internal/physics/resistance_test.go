package physics

import (
	"math"
	"testing"

	"humpspeed/internal/domain"
)

func testSpecs() map[domain.CarType]domain.CarSpec {
	return DefaultCarSpecs()
}

func cut(masses ...float64) domain.Cut {
	cars := make([]domain.Car, 0, len(masses))
	for _, m := range masses {
		cargo := domain.CargoGeneral
		if m < 30 {
			cargo = domain.CargoEmpty
		}
		cars = append(cars, domain.Car{Type: domain.CarC70, MassT: m, Cargo: cargo})
	}
	return domain.Cut{ID: "t", TrackID: "T", Cars: cars}
}

// 空车单位基本阻力必须显著大于重车（核心领域规律）。
func TestEmptyVersusLoadedResistance(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	empty := BuildGroup(cut(23.8), specs, p)
	loaded := BuildGroup(cut(93.8), specs, p)
	empty.SetTemp(10, p)
	loaded.SetTemp(10, p)

	for _, v := range []float64{1.0, 3.0, 5.0} {
		we := empty.BasicResist(v)
		wl := loaded.BasicResist(v)
		if we <= wl {
			t.Fatalf("v=%v 空车阻力 %.3f 应大于重车 %.3f", v, we, wl)
		}
	}
	if got := empty.BasicResist(3.0); got < 1.5 || got > 4.0 {
		t.Fatalf("空车 v=3m/s 单位阻力 %.2f 超出经验区间 1.5~4.0 N/kN", got)
	}
}

// 长车组单位空气阻力应明显小于单车（迎风面积折减）。
func TestLongCutAirResistance(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	single := BuildGroup(cut(93.8), specs, p)
	long5 := BuildGroup(cut(93.8, 93.8, 93.8, 93.8, 93.8), specs, p)

	wa := single.AirResist(4, 0, 1, p.AirCoef)
	wb := long5.AirResist(4, 0, 1, p.AirCoef)
	if wb >= wa {
		t.Fatalf("5 辆重车组空气单位阻力 %.4f 应小于单车 %.4f", wb, wa)
	}
	if wb > wa*0.35 {
		t.Fatalf("长车组空气阻力折减不足：%.4f vs %.4f", wb, wa)
	}
}

// 低温应增大基本阻力。
func TestTemperatureFactor(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	warm := BuildGroup(cut(93.8), specs, p)
	cold := BuildGroup(cut(93.8), specs, p)
	warm.SetTemp(10, p)
	cold.SetTemp(-10, p)
	if cold.BasicResist(3) <= warm.BasicResist(3) {
		t.Fatal("低温阻力应更大")
	}
	// -10℃ 相对 10℃ 增大 12%
	ratio := cold.BasicResist(3) / warm.BasicResist(3)
	if math.Abs(ratio-1.12) > 0.01 {
		t.Fatalf("低温修正比例 %.3f 偏离预期 1.12", ratio)
	}
}

// 下坡净加速度为正、上坡（反坡）净加速度为负。
func TestAccelerationSign(t *testing.T) {
	p := DefaultParams()
	specs := testSpecs()
	g := BuildGroup(cut(93.8), specs, p)
	g.SetTemp(10, p)
	down := g.Acceleration(3, 20, 0, 0, 0, 0, 1, p)
	up := g.Acceleration(2, -1.5, 0, 0, 0, 0, 1, p)
	if down <= 0 {
		t.Fatalf("20‰ 下坡应加速，实际 %.3f m/s²", down)
	}
	if up >= 0 {
		t.Fatalf("1.5‰ 反坡低速应减速，实际 %.3f m/s²", up)
	}
	// 制动使加速度减小
	braked := g.Acceleration(3, 20, 80, 0, 0, 0, 1, p)
	if braked >= down {
		t.Fatal("制动后加速度应减小")
	}
}
