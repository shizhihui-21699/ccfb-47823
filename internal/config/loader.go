// Package config 负责站场与调车计划 JSON 的加载、默认值填充与校验。
package config

import (
	"encoding/json"
	"fmt"
	"os"

	"humpspeed/internal/domain"
	"humpspeed/internal/physics"
)

// LoadYard 加载站场配置并填充默认参数/车型。
func LoadYard(path string) (*domain.Yard, error) {
	raw, err := os.ReadFile(path)
	if err != nil {
		return nil, fmt.Errorf("读取站场配置失败: %w", err)
	}
	var yard domain.Yard
	if err := json.Unmarshal(raw, &yard); err != nil {
		return nil, fmt.Errorf("解析站场配置失败: %w", err)
	}
	if yard.Name == "" {
		yard.Name = "hump-yard"
	}
	yard.Params = mergeParams(yard.Params)
	if len(yard.CarSpecs) == 0 {
		yard.CarSpecs = physics.DefaultCarSpecs()
	}
	if err := validateYard(&yard); err != nil {
		return nil, err
	}
	return &yard, nil
}

// LoadPlan 加载调车计划。
func LoadPlan(path string) (*domain.Plan, error) {
	raw, err := os.ReadFile(path)
	if err != nil {
		return nil, fmt.Errorf("读取调车计划失败: %w", err)
	}
	var plan domain.Plan
	if err := json.Unmarshal(raw, &plan); err != nil {
		return nil, fmt.Errorf("解析调车计划失败: %w", err)
	}
	if len(plan.Cuts) == 0 {
		return nil, fmt.Errorf("调车计划不包含任何车组")
	}
	for i := range plan.Cuts {
		if len(plan.Cuts[i].Cars) == 0 {
			return nil, fmt.Errorf("车组 %s 不包含车辆", plan.Cuts[i].ID)
		}
		if plan.Cuts[i].TrackID == "" {
			return nil, fmt.Errorf("车组 %s 缺少去向股道", plan.Cuts[i].ID)
		}
	}
	return &plan, nil
}

// mergeParams 用默认值补齐零值参数。
func mergeParams(p domain.YardParams) domain.YardParams {
	d := physics.DefaultParams()
	if p.Gravity == 0 {
		p.Gravity = d.Gravity
	}
	if p.RotFactor == 0 {
		p.RotFactor = d.RotFactor
	}
	if p.AirCoef == 0 {
		p.AirCoef = d.AirCoef
	}
	if p.AirAreaLong == 0 {
		p.AirAreaLong = d.AirAreaLong
	}
	if p.SwitchResistDefault == 0 {
		p.SwitchResistDefault = d.SwitchResistDefault
	}
	if p.TempRefC == 0 {
		p.TempRefC = d.TempRefC
	}
	if p.TempCoef == 0 {
		p.TempCoef = d.TempCoef
	}
	if p.HeadwayMarginSec == 0 {
		p.HeadwayMarginSec = d.HeadwayMarginSec
	}
	if p.DefaultCrestSpeed == 0 {
		p.DefaultCrestSpeed = d.DefaultCrestSpeed
	}
	if p.SwitchEntrySpeedLimit == 0 {
		p.SwitchEntrySpeedLimit = d.SwitchEntrySpeedLimit
	}
	if p.CouplingBandMin == 0 {
		p.CouplingBandMin = d.CouplingBandMin
	}
	if p.CouplingBandMax == 0 {
		p.CouplingBandMax = d.CouplingBandMax
	}
	if p.EmptyLineResidual == 0 {
		p.EmptyLineResidual = d.EmptyLineResidual
	}
	if p.StallSpeedEps == 0 {
		p.StallSpeedEps = d.StallSpeedEps
	}
	if p.SimStepM == 0 {
		p.SimStepM = d.SimStepM
	}
	return p
}

func validateYard(y *domain.Yard) error {
	if len(y.Routes) == 0 {
		return fmt.Errorf("站场未定义任何进路")
	}
	for trackID, route := range y.Routes {
		if route.TrackID == "" {
			return fmt.Errorf("进路 %s 缺少 trackId", trackID)
		}
		if len(route.Grades) == 0 {
			return fmt.Errorf("进路 %s 缺少坡度剖面", trackID)
		}
		if len(route.Retarders) == 0 {
			return fmt.Errorf("进路 %s 未配置减速器", trackID)
		}
		for _, rid := range route.Retarders {
			if _, ok := y.Retarders[rid]; !ok {
				return fmt.Errorf("进路 %s 引用了不存在的减速器 %s", trackID, rid)
			}
		}
		for _, sid := range route.SwitchIDs {
			if _, ok := y.Switches[sid]; !ok {
				return fmt.Errorf("进路 %s 引用了不存在的道岔 %s", trackID, sid)
			}
		}
		if _, ok := y.Tracks[route.TrackID]; !ok {
			return fmt.Errorf("进路 %s 引用了不存在的调车线 %s", trackID, route.TrackID)
		}
	}
	return nil
}
