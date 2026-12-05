// Package domain 定义驼峰溜放速度控制服务的领域模型：
// 调车计划（车组/钩）、站场线路（坡度、曲线、道岔、减速器、股道）与输入输出报文。
package domain

// CarType 车型标识。本服务内置敞车 C70、棚车 P70 两种典型车型参数，
// 车型参数可在站场配置中扩展。
type CarType string

const (
	CarC70 CarType = "C70" // 敞车
	CarP70 CarType = "P70" // 棚车
)

// CargoKind 货物类型，用于修正允许连挂速度。
type CargoKind string

const (
	CargoGeneral   CargoKind = "general"   // 普通货物，允许较大连挂速度
	CargoFragile   CargoKind = "fragile"   // 易碎货物，压缩连挂速度带
	CargoHazardous CargoKind = "hazardous" // 危险货物，从严控制
	CargoEmpty     CargoKind = "empty"     // 空车
)

// CarSpec 单车车型参数。
type CarSpec struct {
	Type        CarType `json:"type"`
	EmptyMass   float64 `json:"emptyMassT"`   // 自重，t
	LoadCap     float64 `json:"loadCapT"`     // 标记载重，t
	Length      float64 `json:"lengthM"`      // 车辆全长（含车钩），m
	FrontArea   float64 `json:"frontAreaM2"`  // 正面投影面积，m²
	// 基本阻力经验系数（单位阻力 N/kN，速度 v 单位 km/h）：
	// w0 = a + b*v + c*v^2
	ResistEmpty [3]float64 `json:"resistEmpty"` // 空车 [a,b,c]
	ResistFull  [3]float64 `json:"resistFull"`  // 重车 [a,b,c]
}

// Car 一钩中的单节车。
type Car struct {
	Type   CarType   `json:"type"`
	MassT  float64   `json:"massT"` // 实际总重（自重+载重），t
	Cargo  CargoKind `json:"cargo"`
}

// Cut 一钩（一个溜放车组）：解体计划中连续摘钩、去向相同的若干车辆。
type Cut struct {
	ID        string  `json:"id"`
	TrackID   string  `json:"trackId"`   // 去向调车线
	Cars      []Car   `json:"cars"`      // 车组构成（决定空重、长短）
	Coupling  float64 `json:"couplingM"` // 该钩在调车线上的停留车位置（自调车线入口起算的距离，m）；空线给 0
	// CouplingSpeedBand 可选：按货物类型覆盖默认连挂速度带 [min,max]，m/s
	CouplingSpeedBand *[2]float64 `json:"couplingSpeedBand,omitempty"`
}

// Plan 一列车的解体调车计划。
type Plan struct {
	Name string  `json:"name"`
	Cuts []Cut   `json:"cuts"`
	Env  EnvCond `json:"env"`
}

// EnvCond 环境条件。
type EnvCond struct {
	TempC      float64 `json:"tempC"`      // 气温 ℃
	WindSpeed  float64 `json:"windSpeedMps"` // 风速，m/s，正数表示逆风（迎着溜放方向），负数顺风
	CrestSpeed float64 `json:"crestSpeedMps"` // 峰顶推送（摘钩）速度，m/s；0 时用站场默认值
}

// 以下为站场描述部分 -----------------------------------------------------

// GradePoint 变坡点：自峰顶起算距离 s（m）处的坡度（千分率，下坡为正）。
// 相邻变坡点之间坡度恒定。
type GradePoint struct {
	S     float64 `json:"sM"`
	Grade float64 `json:"gradePermil"`
}

// Curve 曲线段（按进路方向给出起止位置）。
type Curve struct {
	FromM  float64 `json:"fromM"`
	ToM    float64 `json:"toM"`
	Radius float64 `json:"radiusM"` // 半径 m；直线给 0 或省略
}

// Switch 分路道岔。
type Switch struct {
	ID       string  `json:"id"`
	AtM      float64 `json:"atM"`        // 岔心（尖轨转换段中点）距峰顶里程，m
	LengthM  float64 `json:"lengthM"`    // 转换段影响长度，m
	Resist   float64 `json:"resistNKiloN"` // 侧向通过附加单位阻力，N/kN
	ThrowSec float64 `json:"throwSec"`   // 转换（动作）时间，s
}

// Retarder 减速器（制动位）。
type Retarder struct {
	ID       string  `json:"id"`
	FromM    float64 `json:"fromM"`
	ToM      float64 `json:"toM"`
	BrakeMax float64 `json:"brakeMaxNKiloN"` // 最大单位制动力，N/kN
	VMinExit float64 `json:"vMinExitMps"`    // 允许的最低出口（缓解）速度，m/s
}

// TrackRoute 某条调车线对应的溜放进路：自峰顶至调车线末端的全部特征。
type TrackRoute struct {
	TrackID   string     `json:"trackId"`
	Grades    []GradePoint `json:"grades"`
	Curves    []Curve    `json:"curves"`
	SwitchIDs []string   `json:"switchIds"` // 进路经过的分路道岔（按通过顺序）
	Retarders []string   `json:"retarderIds"` // 进路上的减速器（按通过顺序）
	WindCos   float64    `json:"windCos"`   // 进路方向与风向夹角余弦（用于分解相对风速）
	UsableLen float64    `json:"usableLenM"` // 调车线有效长（入口→末端），m
}

// Track 调车线运行态之外的静态信息。
type Track struct {
	ID          string  `json:"id"`
	Name        string  `json:"name"`
	EntryAtM    float64 `json:"entryAtM"` // 调车线入口（最后分路道岔出清点）距峰顶里程，m
	DefaultOccupied float64 `json:"defaultOccupiedM"` // 初始停留车位置（自入口起算），m；0 表示空线
}

// Yard 完整站场描述与全局参数。
type Yard struct {
	Name      string              `json:"name"`
	CarSpecs  map[CarType]CarSpec `json:"carSpecs"`
	Switches  map[string]Switch   `json:"switches"`
	Retarders map[string]Retarder `json:"retarders"`
	Tracks    map[string]Track    `json:"tracks"`
	Routes    map[string]TrackRoute `json:"routes"`
	Params    YardParams          `json:"params"`
}

// YardParams 全局计算参数（均给出工程默认值，可按现场标定覆盖）。
type YardParams struct {
	Gravity          float64 `json:"gravity"`          // 重力加速度 m/s²
	RotFactor        float64 `json:"rotFactor"`        // 转动质量系数 γ（平动等效质量放大）
	AirCoef          float64 `json:"airCoef"`          // 空气阻力系数 k（Cd*rho/2）
	AirAreaLong      float64 `json:"airAreaLongFactor"` // 长车组有效迎风面积折减（每多一节的递增量系数）
	SwitchResistDefault float64 `json:"switchResistDefaultNKiloN"`
	TempRefC         float64 `json:"tempRefC"`         // 阻力标定基准气温 ℃
	TempCoef         float64 `json:"tempCoefPerC"`     // 每低于基准 1℃ 基本阻力乘子增量
	HeadwayMarginSec float64 `json:"headwayMarginSec"` // 道岔间隔安全裕量，s
	DefaultCrestSpeed float64 `json:"defaultCrestSpeedMps"`
	SwitchEntrySpeedLimit float64 `json:"switchEntrySpeedLimitMps"` // 道岔区入口限速 m/s
	CouplingBandMin  float64 `json:"couplingBandMinMps"` // 默认连挂速度带下缘
	CouplingBandMax  float64 `json:"couplingBandMaxMps"` // 默认连挂速度带上缘
	EmptyLineResidual float64 `json:"emptyLineResidualMps"` // 空线溜至末端的目标余速
	StallSpeedEps    float64 `json:"stallSpeedEpsMps"` // 途停判定速度阈值
	SimStepM         float64 `json:"simStepM"` // 积分步长，m
}

// RetarderCommand 服务输出的某减速器控制指令。
type RetarderCommand struct {
	RetarderID string  `json:"retarderId"`
	ExitSpeed  float64 `json:"exitSpeedMps"` // 目标出口速度 m/s
	BrakeLevel float64 `json:"brakeLevel"`   // 制动等级 0~1（制动力/最大制动力）
	HoldSec    float64 `json:"holdSec"`      // 建议延时（停车等待）时间，s
	Note       string  `json:"note,omitempty"`
}

// CutResult 单钩解算结果。
type CutResult struct {
	CutID      string            `json:"cutId"`
	TrackID    string            `json:"trackId"`
	Commands   []RetarderCommand `json:"commands"`
	// 各道岔的通过预测时刻（车组前端到达岔心），s（自本钩摘钩起算的相对时刻 + 全局时刻）
	SwitchPass []SwitchPass `json:"switchPass"`
	CouplingSpeed float64    `json:"couplingSpeedMps"` // 预测连挂速度 m/s；0 表示途停
	StopDistance  float64    `json:"stopDistanceM"`    // 预测停车点距调车线入口距离，m；未停车给 -1
	Warnings   []string          `json:"warnings"`
	Status     string            `json:"status"` // ok / warning / infeasible
}

// SwitchPass 道岔通过时刻预测。
type SwitchPass struct {
	SwitchID      string  `json:"switchId"`
	ArriveGlobal  float64 `json:"arriveGlobalSec"` // 全局时刻（自首钩摘钩），s
	ClearGlobal   float64 `json:"clearGlobalSec"`  // 车组尾部出清转换段时刻，s
}

// PlanResult 整列解算结果。
type PlanResult struct {
	PlanName string      `json:"planName"`
	Cuts     []CutResult `json:"cuts"`
	// 整列解体完成（最后一钩进入调车线）时刻，s
	TotalTimeSec float64 `json:"totalTimeSec"`
	// 平均推峰钩间隔，s
	AvgHeadwaySec float64 `json:"avgHeadwaySec"`
	Warnings      []string `json:"warnings"`
}
