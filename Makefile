.PHONY: build test vet race run serve clean

build:
	go build ./...

test:
	go test ./...

vet:
	go vet ./...

race:
	go test -race ./...

run:
	go run ./cmd/humpspeed solve

serve:
	go run ./cmd/humpspeed serve --addr :8080

clean:
	rm -f result.json humpspeed
