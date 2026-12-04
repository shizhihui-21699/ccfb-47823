// Command humpserver exposes the hump speed-planning service over HTTP.
//
//	POST /api/v1/plans   compute retarder exit speeds for a PlanRequest
//	GET  /api/v1/yard    return the reference yard topology/parameters
//	GET  /healthz        liveness probe
package main

import (
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"log"
	"net/http"
	"time"

	"humpcontrol/pkg/hump"
)

func main() {
	addr := flag.String("addr", ":8080", "listen address")
	flag.Parse()

	svc := hump.NewService(hump.DefaultYard())
	mux := http.NewServeMux()

	mux.HandleFunc("GET /healthz", func(w http.ResponseWriter, r *http.Request) {
		writeJSON(w, http.StatusOK, map[string]any{"status": "ok", "time": time.Now().UTC().Format(time.RFC3339)})
	})

	mux.HandleFunc("GET /api/v1/yard", func(w http.ResponseWriter, r *http.Request) {
		writeJSON(w, http.StatusOK, svc.Yard)
	})

	mux.HandleFunc("POST /api/v1/plans", func(w http.ResponseWriter, r *http.Request) {
		var req hump.PlanRequest
		dec := json.NewDecoder(http.MaxBytesReader(w, r.Body, 4<<20))
		dec.DisallowUnknownFields()
		if err := dec.Decode(&req); err != nil {
			writeError(w, http.StatusBadRequest, "invalid JSON request: "+err.Error())
			return
		}
		resp, err := svc.Compute(req)
		if err != nil {
			writeError(w, http.StatusUnprocessableEntity, err.Error())
			return
		}
		writeJSON(w, http.StatusOK, resp)
	})

	mux.HandleFunc("GET /", func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path != "/" {
			writeError(w, http.StatusNotFound, "not found")
			return
		}
		w.Header().Set("Content-Type", "text/plain; charset=utf-8")
		fmt.Fprintln(w, "humpcontrol speed-planning service")
		fmt.Fprintln(w, "POST /api/v1/plans  (JSON PlanRequest)")
		fmt.Fprintln(w, "GET  /api/v1/yard")
		fmt.Fprintln(w, "GET  /healthz")
	})

	log.Printf("humpserver listening on %s (yard: %s)", *addr, svc.Yard.Name)
	srv := &http.Server{
		Addr:              *addr,
		Handler:           logRequests(mux),
		ReadHeaderTimeout: 10 * time.Second,
	}
	if err := srv.ListenAndServe(); err != nil && !errors.Is(err, http.ErrServerClosed) {
		log.Fatalf("server error: %v", err)
	}
}

func logRequests(h http.Handler) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		start := time.Now()
		h.ServeHTTP(w, r)
		log.Printf("%s %s %s", r.Method, r.URL.Path, time.Since(start).Round(time.Millisecond))
	})
}

func writeJSON(w http.ResponseWriter, status int, v any) {
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.WriteHeader(status)
	enc := json.NewEncoder(w)
	enc.SetIndent("", "  ")
	_ = enc.Encode(v)
}

func writeError(w http.ResponseWriter, status int, msg string) {
	writeJSON(w, status, map[string]any{"error": msg})
}
