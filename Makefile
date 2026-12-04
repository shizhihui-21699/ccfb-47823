.PHONY: build test vet race run sample server clean

build:
	go build -o bin/humpctl ./cmd/humpctl
	go build -o bin/humpserver ./cmd/humpserver

test:
	go test ./...

vet:
	go vet ./...

race:
	go test -race ./pkg/hump/

# Run the CLI report on the bundled sample plan.
run:
	go run ./cmd/humpctl -f examples/plan.json

# Print the full JSON response for the sample plan.
json:
	go run ./cmd/humpctl -f examples/plan.json -json

# Start the HTTP service on :8080 (override with ADDR=127.0.0.1:18080).
ADDR ?= :8080
server:
	go run ./cmd/humpserver -addr $(ADDR)

clean:
	rm -rf bin
