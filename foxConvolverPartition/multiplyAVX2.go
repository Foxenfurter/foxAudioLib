//go:build goexperiment.simd && amd64

package foxConvolverPartition

import (
	"simd/archsimd"
	"unsafe"
)

// Needs GOEXPERIMENT=simd. That package is experimental and its function names change between
// Go releases: if this file stops compiling after a Go upgrade, drop simd from GOEXPERIMENT
// and the plain loop is used instead, with the same output.

var haveAVX2 = archsimd.X86.AVX2()

// multiplyAddAVX2 is multiplyAddPlain two bins at a time. It rounds at the same points, so the
// results are identical to the bit.
func multiplyAddAVX2(res, audio, impulse []complex128) {
	n := len(res)
	audio, impulse = audio[:n], impulse[:n]
	pairs := n &^ 1
	for i := 0; i < pairs; i += 2 {
		r := (*[4]float64)(unsafe.Pointer(&res[i]))
		a := archsimd.LoadFloat64x4Array((*[4]float64)(unsafe.Pointer(&audio[i])))
		h := archsimd.LoadFloat64x4Array((*[4]float64)(unsafe.Pointer(&impulse[i])))
		hRe := h.ConcatPermuteScalarsGrouped(0, 2, h)
		hIm := h.ConcatPermuteScalarsGrouped(1, 3, h)
		swapped := a.ConcatPermuteScalarsGrouped(1, 2, a) // [im re im re]
		product := a.Mul(hRe).AddOddSubEven(swapped.Mul(hIm))
		archsimd.LoadFloat64x4Array(r).Add(product).StoreArray(r)
	}
	archsimd.ClearAVXUpperBits() // the ordinary code that follows runs slowly without this
	multiplyAddPlain(res[pairs:], audio[pairs:], impulse[pairs:])
}
