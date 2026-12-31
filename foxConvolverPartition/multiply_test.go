package foxConvolverPartition

import (
	"bytes"
	"encoding/gob"
	"fmt"
	"math"
	"math/rand"
	"testing"
)

func randomBins(r *rand.Rand, n int) []complex128 {
	out := make([]complex128, n)
	for i := range out {
		scale := math.Pow(10, float64(r.Intn(12)-6))
		out[i] = complex(r.NormFloat64()*scale, r.NormFloat64()*scale)
	}
	return out
}

// The plain and vector loops must both give exactly what one bin at a time gives.
func TestMultiplyAddSameBits(t *testing.T) {
	t.Logf("vector loop in use: %t", haveSIMD)
	loops := map[string]func(res, audio, impulse []complex128){"plain": multiplyAddPlain, "chosen": multiplyAdd}
	if haveSIMD {
		loops["vector"] = multiplyAddSIMD
	}
	r := rand.New(rand.NewSource(1))
	for _, n := range []int{0, 1, 2, 3, 4, 5, 7, 8, 129, 4097, 8193} {
		audio, impulse, start := randomBins(r, n), randomBins(r, n), randomBins(r, n)
		want := append([]complex128{}, start...)
		for i := range want {
			want[i] += audio[i] * impulse[i]
		}
		for name, loop := range loops {
			got := append([]complex128{}, start...)
			loop(got, audio, impulse)
			for i := range want {
				if math.Float64bits(real(got[i])) != math.Float64bits(real(want[i])) ||
					math.Float64bits(imag(got[i])) != math.Float64bits(imag(want[i])) {
					t.Fatalf("%s, %d bins: bin %d is %v, want %v", name, n, i, got[i], want[i])
				}
			}
		}
	}
}

// keepSizes restores the package-wide partition sizes when the test ends.
func keepSizes(t *testing.T) {
	old := PartitionedChunkSize
	t.Cleanup(func() { SetPartitionSizes(old) })
}

func TestSavedFilterRoundTrip(t *testing.T) {
	keepSizes(t)
	SetPartitionSizes(256)
	saved := NewPartitionedConvolver([]float64{0.5, 0.25, -0.125}, 0)
	saved.initializePartitions()
	data, err := saved.GobEncode()
	if err != nil {
		t.Fatal(err)
	}
	var loaded PartitionedConvolver
	if err := loaded.GobDecode(data); err != nil {
		t.Fatal(err)
	}
	if loaded.MaxGain != saved.MaxGain || loaded.MaxGain == 0 || loaded.numPartitions != saved.numPartitions {
		t.Errorf("loaded gain %v, %d partitions; saved %v, %d", loaded.MaxGain, loaded.numPartitions, saved.MaxGain, saved.numPartitions)
	}
}

// A filter saved before the version was added holds the old level, so it must be refused, and
// must not change the partition sizes on the way.
func TestOldSavedFilterIsRefused(t *testing.T) {
	keepSizes(t)
	SetPartitionSizes(256)
	var buf bytes.Buffer
	enc := gob.NewEncoder(&buf)
	for _, v := range []any{4096, 8192, 4097, 4096, 4096, []float64{1}, 1, 4096, 1, 1,
		[][]complex128{make([]complex128, 4097)}, 1.0, 1.0} {
		if err := enc.Encode(v); err != nil {
			t.Fatal(err)
		}
	}
	var loaded PartitionedConvolver
	if err := loaded.GobDecode(buf.Bytes()); err == nil {
		t.Error("a filter saved by an earlier version was accepted")
	}
	if PartitionedChunkSize != 256 {
		t.Errorf("partition size changed to %d", PartitionedChunkSize)
	}
}

func newBenchConvolver(chunk, taps int) (*PartitionedConvolver, []float64) {
	SetPartitionSizes(chunk)
	r := rand.New(rand.NewSource(1))
	impulse, block := make([]float64, taps), make([]float64, chunk)
	for i := range impulse {
		impulse[i] = r.NormFloat64() * 1e-3
	}
	for i := range block {
		block[i] = r.NormFloat64()
	}
	pc := NewPartitionedConvolver(impulse, 0)
	pc.initializePartitions()
	for i := 0; i <= pc.ringSize; i++ {
		pc.processChunk(block, true)
	}
	return pc, block
}

// The block sizes in use at every rate must run without allocating.
func TestProcessChunkDoesNotAllocate(t *testing.T) {
	keepSizes(t)
	for _, chunk := range []int{4096, 8192} {
		pc, block := newBenchConvolver(chunk, 3*chunk)
		// A garbage collection may empty the buffer pool, so allow well under one per block
		if n := testing.AllocsPerRun(200, func() { pc.processChunk(block, true) }); n >= 1 {
			t.Errorf("block of %d: %v allocations", chunk, n)
		}
	}
}

// ms/s is the milliseconds of work for each second of audio, for one channel and a 1 s filter.
func BenchmarkProcessChunk(b *testing.B) {
	old := PartitionedChunkSize
	defer SetPartitionSizes(old)
	for _, c := range []struct{ rate, chunk int }{{44100, 4096}, {96000, 4096}, {192000, 8192}} {
		b.Run(fmt.Sprint(c.rate), func(b *testing.B) {
			pc, block := newBenchConvolver(c.chunk, c.rate)
			b.ReportAllocs()
			b.ResetTimer()
			for i := 0; i < b.N; i++ {
				pc.processChunk(block, true)
			}
			b.StopTimer()
			b.ReportMetric(b.Elapsed().Seconds()*1000/float64(b.N)*float64(c.rate)/float64(c.chunk), "ms/s")
		})
	}
}

// Small fits the first-level cache. Large walks 64 partitions, as a long impulse does, so it also shows
// how far memory speed limits the gain.
func BenchmarkMultiplyAdd(b *testing.B) {
	r := rand.New(rand.NewSource(1))
	for _, size := range []struct {
		name             string
		bins, partitions int
	}{{"small", 257, 1}, {"large", 8193, 64}} {
		res := make([]complex128, size.bins)
		audio, impulse := make([][]complex128, size.partitions), make([][]complex128, size.partitions)
		for p := range audio {
			audio[p], impulse[p] = randomBins(r, size.bins), randomBins(r, size.bins)
		}
		for _, loop := range []struct {
			name string
			f    func(res, audio, impulse []complex128)
		}{{"plain", multiplyAddPlain}, {"vector", multiplyAddSIMD}} {
			b.Run(size.name+"/"+loop.name, func(b *testing.B) {
				for b.Loop() {
					clear(res)
					for p := range audio {
						loop.f(res, audio[p], impulse[p])
					}
				}
				b.ReportMetric(float64(b.Elapsed().Nanoseconds())/float64(b.N*size.bins*size.partitions), "ns/bin")
			})
		}
	}
}
