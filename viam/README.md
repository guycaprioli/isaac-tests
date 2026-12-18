# Viam layer

- `cell-local.json`: a viam-server config with no cloud account: the
  `viam:ufactory:xArm850` arm on the Docker controller at 127.0.0.1:502,
  served on 127.0.0.1:8080 without TLS. Run it with
  `~/viam/bin/viam-server.AppImage -config ~/viam/config/cell-local.json -no-tls`.
- `ufactory-module-sim.patch`: applied to
  github.com/viam-modules/viam-ufactory-xarm at v1.1.38 (built with
  `go build -o bin/viam-xarm .`, Go 1.27 in `~/viam/go`). It adds a debug
  trace of every register sent and, when the module's environment has
  `VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` set, tolerates the Docker
  simulator never answering the servo-enable register 0x0B. A real
  controller answers it, so the flag is for the simulator only.
- `../viam-v1.py`: the probe (run with `~/env_viam/bin/python`).
