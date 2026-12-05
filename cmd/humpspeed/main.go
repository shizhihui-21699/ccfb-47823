// Command humpspeed 是驼峰溜放速度控制服务的入口：
//
//	humpspeed solve --yard configs/yard.json --plan configs/plan.json
//	   本地求解并打印各车组减速器出口速度
//	humpspeed serve --yard configs/yard.json --addr :8080
//	   启动 HTTP 服务，POST /api/v1/plans/solve 提交调车计划
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"log"
	"net/http"
	"os"

	"humpspeed/internal/config"
	"humpspeed/internal/control"
	"humpspeed/internal/domain"
)

func main() {
	if len(os.Args) < 2 {
		usage()
		os.Exit(2)
	}
	switch os.Args[1] {
	case "solve":
		runSolve(os.Args[2:])
	case "serve":
		runServe(os.Args[2:])
	case "-h", "--help", "help":
		usage()
	default:
		fmt.Fprintf(os.Stderr, "未知子命令 %q\n", os.Args[1])
		usage()
		os.Exit(2)
	}
}

func usage() {
	fmt.Fprint(os.Stderr, `humpspeed — 驼峰溜放速度控制服务

用法:
  humpspeed solve --yard <yard.json> --plan <plan.json> [--out result.json]
  humpspeed serve --yard <yard.json> [--addr :8080]
`)
}

func runSolve(args []string) {
	fs := flag.NewFlagSet("solve", flag.ExitOnError)
	yardPath := fs.String("yard", "configs/yard.json", "站场配置文件")
	planPath := fs.String("plan", "configs/plan.json", "调车计划文件")
	outPath := fs.String("out", "", "结果输出 JSON 文件（缺省打印到终端）")
	_ = fs.Parse(args)

	yard, err := config.LoadYard(*yardPath)
	if err != nil {
		log.Fatalf("加载站场失败: %v", err)
	}
	plan, err := config.LoadPlan(*planPath)
	if err != nil {
		log.Fatalf("加载计划失败: %v", err)
	}
	result := control.NewPlanner(yard).Solve(*plan)
	printSummary(result)

	raw, _ := json.MarshalIndent(result, "", "  ")
	if *outPath != "" {
		if err := os.WriteFile(*outPath, raw, 0o644); err != nil {
			log.Fatalf("写出结果失败: %v", err)
		}
		fmt.Printf("\n完整结果已写入 %s\n", *outPath)
	} else {
		fmt.Println(string(raw))
	}
}

func runServe(args []string) {
	fs := flag.NewFlagSet("serve", flag.ExitOnError)
	yardPath := fs.String("yard", "configs/yard.json", "站场配置文件")
	addr := fs.String("addr", ":8080", "监听地址")
	_ = fs.Parse(args)

	yard, err := config.LoadYard(*yardPath)
	if err != nil {
		log.Fatalf("加载站场失败: %v", err)
	}
	planner := control.NewPlanner(yard)

	mux := http.NewServeMux()
	mux.HandleFunc("/healthz", func(w http.ResponseWriter, _ *http.Request) {
		w.WriteHeader(http.StatusOK)
		_, _ = w.Write([]byte("ok"))
	})
	mux.HandleFunc("/api/v1/plans/solve", func(w http.ResponseWriter, r *http.Request) {
		if r.Method != http.MethodPost {
			http.Error(w, "仅支持 POST", http.StatusMethodNotAllowed)
			return
		}
		var plan domain.Plan
		dec := json.NewDecoder(http.MaxBytesReader(w, r.Body, 4<<20))
		dec.DisallowUnknownFields()
		if err := dec.Decode(&plan); err != nil {
			http.Error(w, fmt.Sprintf("请求体解析失败: %v", err), http.StatusBadRequest)
			return
		}
		if len(plan.Cuts) == 0 {
			http.Error(w, "计划不包含车组", http.StatusBadRequest)
			return
		}
		result := planner.Solve(plan)
		w.Header().Set("Content-Type", "application/json; charset=utf-8")
		_ = json.NewEncoder(w).Encode(result)
	})

	log.Printf("驼峰调速服务监听 %s（站场 %s，%d 条进路）", *addr, yard.Name, len(yard.Routes))
	if err := http.ListenAndServe(*addr, mux); err != nil {
		log.Fatal(err)
	}
}

func printSummary(r domain.PlanResult) {
	fmt.Printf("=== %s 求解结果 ===\n", r.PlanName)
	fmt.Printf("整列解体时刻 %.1fs，平均钩间隔 %.1fs，告警 %d 条\n\n",
		r.TotalTimeSec, r.AvgHeadwaySec, len(r.Warnings))
	for _, c := range r.Cuts {
		fmt.Printf("车组 %-4s -> %s  状态=%s  连挂速度=%.2f m/s\n",
			c.CutID, c.TrackID, c.Status, c.CouplingSpeed)
		for _, cmd := range c.Commands {
			extra := ""
			if cmd.HoldSec > 0 {
				extra = fmt.Sprintf("  等待%.1fs", cmd.HoldSec)
			}
			fmt.Printf("    %s: 出口 %.2f m/s  制动等级 %.2f%s\n",
				cmd.RetarderID, cmd.ExitSpeed, cmd.BrakeLevel, extra)
		}
		for _, w := range c.Warnings {
			fmt.Printf("    ⚠ %s\n", w)
		}
	}
}
