//go:build goexperiment.simd && (amd64 || arm64)

// Package: github.com/Foxenfurter/foxAudioLib/foxStreamResampler
// filename poly_simd.go
//
// push with the sums in vector registers (Go's simd/archsimd, GOEXPERIMENT=simd, Go 1.27 or later): four outputs at a
// time. This half is shared; sums4 and sums1 are in poly_avx2.go (amd64) and poly_neon.go (arm64). Every output is
// pushScalar's to the bit (TestPushSIMDBits). archsimd is experimental and its names have changed between Go
// releases: if this stops compiling after an upgrade, drop simd from GOEXPERIMENT and the scalar loop is used instead.
package foxStreamResampler

import "slices"

// pushSIMD: push with every output's window and phase gathered first, their dot products four at a time.
func (s *poly) pushSIMD(x []float64, out []float64) []float64 {
	s.buf = append(s.buf, x...)
	K, L, M := s.K, s.L, s.M
	last := s.base + int64(len(s.buf)) - 1
	at, ph := s.at[:0], s.ph[:0]
	for s.i <= last {
		at = append(at, int(s.i-s.base)-(K-1))
		ph = append(ph, s.p)
		s.p += M
		for s.p >= L {
			s.p -= L
			s.i++
		}
	}
	s.at, s.ph = at, ph
	n := len(out)
	out = slices.Grow(out, len(at))[:n+len(at)]
	dotsSIMD(s.buf, s.h, at, ph, K, out[n:])
	s.trim()
	return out
}

// dotsSIMD: out[k] = phase ph[k]'s taps on the K inputs from buf[at[k]], summed as pushScalar sums them: the first
// K &^ 3 taps in the vectors (sums4, sums1), the rest in finish.
func dotsSIMD(buf []float64, h [][]float64, at, ph []int, K int, out []float64) {
	n4 := K &^ 3
	k := 0
	for ; k+4 <= len(out); k += 4 {
		w0, w1, w2, w3 := buf[at[k]:at[k]+K], buf[at[k+1]:at[k+1]+K], buf[at[k+2]:at[k+2]+K], buf[at[k+3]:at[k+3]+K]
		h0, h1, h2, h3 := h[ph[k]][:K], h[ph[k+1]][:K], h[ph[k+2]][:K], h[ph[k+3]][:K]
		var s0, s1, s2, s3 [4]float64
		if n4 > 0 {
			sums4(&s0, &s1, &s2, &s3, h0, h1, h2, h3, w0, w1, w2, w3, n4)
		}
		out[k], out[k+1], out[k+2], out[k+3] = finish(&s0, h0, w0, n4), finish(&s1, h1, w1, n4), finish(&s2, h2, w2, n4), finish(&s3, h3, w3, n4)
	}
	for ; k < len(out); k++ {
		w, hh := buf[at[k]:at[k]+K], h[ph[k]][:K]
		var s [4]float64
		if n4 > 0 {
			sums1(&s, hh, w, n4)
		}
		out[k] = finish(&s, hh, w, n4)
	}
}

// finish: pushScalar's ending from the four sums in s: the taps from j on into the first, then (a0+a1)+(a2+a3).
func finish(s *[4]float64, h, w []float64, j int) float64 {
	a0 := s[0]
	for ; j < len(w); j++ {
		a0 += h[j] * w[j]
	}
	return (a0 + s[1]) + (s[2] + s[3])
}
