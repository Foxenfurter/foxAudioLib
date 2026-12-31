//go:build !goexperiment.simd || !(amd64 || arm64)

package foxConvolverPartition

const haveSIMD = false

func multiplyAddSIMD(res, audio, impulse []complex128) { multiplyAddPlain(res, audio, impulse) }
