// Package: github.com/Foxenfurter/foxAudioLib/foxStreamResampler
// filename convert.go
//
// Resampling a whole buffer at once, for impulses and other short files.
package foxStreamResampler

// Steep: the linear-phase filter flat to 99% of the lower rate's Nyquist, for data that should keep its whole band.
func Steep(inRate, outRate int) Choice {
	if IsHiRes(min(inRate, outRate)) {
		return Choice{Length: ExtraLong, Phase: Linear}
	}
	return Choice{Length: Long, Phase: Linear}
}

// Convert resamples every channel (all the same length) of a whole buffer. The output is time-aligned with the input,
// at the same level, and round(frames * outRate / inRate) frames long.
func Convert(samples [][]float64, inRate, outRate int, c Choice) ([][]float64, error) {
	u, err := New(inRate, outRate, len(samples), c, c)
	if err != nil || inRate == outRate {
		return samples, err
	}
	out := u.Process(samples)
	for ch, end := range u.Flush() {
		out[ch] = append(out[ch], end...)
	}
	return out, nil
}
