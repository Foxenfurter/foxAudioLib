//go:build goexperiment.simd && arm64

package foxConvolverPartition

import (
	"simd/archsimd"
	"unsafe"
)

// Needs GOEXPERIMENT=simd, as multiplyAVX2.go does. Every arm64 CPU has NEON.
const haveSIMD = true

// multiplyAddSIMD is multiplyAddPlain four bins at a time. The pairs overlap because the Raspberry
// Pi 3's CPU runs in order and would otherwise wait for each bin's sums. It multiplies, fuses and
// adds as Go compiles the plain loop on arm64, so the results are identical to the bit.
func multiplyAddSIMD(res, audio, impulse []complex128) {
	n := len(res)
	audio, impulse = audio[:n], impulse[:n]
	fours := n &^ 3
	for i := 0; i < fours; i += 4 {
		r := (*[4][2]float64)(unsafe.Pointer(&res[i]))
		a := (*[4][2]float64)(unsafe.Pointer(&audio[i]))
		h := (*[4][2]float64)(unsafe.Pointer(&impulse[i]))

		aRe0, aIm0 := split(&a[0], &a[1])
		hRe0, hIm0 := split(&h[0], &h[1])
		aRe1, aIm1 := split(&a[2], &a[3])
		hRe1, hIm1 := split(&h[2], &h[3])

		re0, im0 := aRe0.Mul(hRe0), aRe0.Mul(hIm0)
		re1, im1 := aRe1.Mul(hRe1), aRe1.Mul(hIm1)
		re0, im0 = aIm0.MulAdd(hIm0.Neg(), re0), aIm0.MulAdd(hRe0, im0)
		re1, im1 = aIm1.MulAdd(hIm1.Neg(), re1), aIm1.MulAdd(hRe1, im1)

		addJoined(&r[0], &r[1], re0, im0)
		addJoined(&r[2], &r[3], re1, im1)
	}
	multiplyAddPlain(res[fours:], audio[fours:], impulse[fours:])
}

// split loads two bins as their real parts and their imaginary parts.
func split(bin0, bin1 *[2]float64) (re, im archsimd.Float64x2) {
	x := archsimd.LoadFloat64x2Array(bin0).ToBits()
	y := archsimd.LoadFloat64x2Array(bin1).ToBits()
	return x.InterleaveLo(y).BitsToFloat64(), x.InterleaveHi(y).BitsToFloat64()
}

// addJoined adds two bins, given as real parts and imaginary parts, to bin0 and bin1.
func addJoined(bin0, bin1 *[2]float64, re, im archsimd.Float64x2) {
	x, y := re.ToBits(), im.ToBits()
	archsimd.LoadFloat64x2Array(bin0).Add(x.InterleaveLo(y).BitsToFloat64()).StoreArray(bin0)
	archsimd.LoadFloat64x2Array(bin1).Add(x.InterleaveHi(y).BitsToFloat64()).StoreArray(bin1)
}
