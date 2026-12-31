//go:build !goexperiment.simd || !(amd64 || arm64)

// Package: github.com/Foxenfurter/foxAudioLib/foxStreamResampler
// filename poly_nosimd.go
//
// A build without vector loops: push is pushScalar.
package foxStreamResampler

const haveSIMD = false

func (s *poly) pushSIMD(x []float64, out []float64) []float64 { return s.pushScalar(x, out) }
