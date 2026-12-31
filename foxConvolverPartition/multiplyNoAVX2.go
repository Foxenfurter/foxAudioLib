//go:build !goexperiment.simd || !amd64

package foxConvolverPartition

const haveAVX2 = false

func multiplyAddAVX2(res, audio, impulse []complex128) { multiplyAddPlain(res, audio, impulse) }
