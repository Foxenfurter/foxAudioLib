package skipTest

import (
	"bytes"
	"encoding/binary"
	"os"
	"path/filepath"
	"runtime"
	"testing"
	"time"

	"github.com/Foxenfurter/foxAudioLib/foxAudioDecoder"
)

const (
	skipTestRate   = 44100
	skipTestFrames = 10 * skipTestRate // 1.7 MB, well past the decoder's 512 KB buffer
)

// skipTestValue gives each frame a value that identifies it (unique within any 30000 frames).
func skipTestValue(frame int) int16 { return int16(frame%30000 + 1) }

func skipTestAudio(order binary.ByteOrder) []byte {
	data := make([]byte, 0, skipTestFrames*4)
	for i := 0; i < skipTestFrames; i++ {
		var frame [4]byte
		order.PutUint16(frame[0:], uint16(skipTestValue(i)))
		order.PutUint16(frame[2:], uint16(skipTestValue(i)))
		data = append(data, frame[:]...)
	}
	return data
}

// skipTestWav has a chunk after the audio, which must never be played.
func skipTestWav() []byte {
	audio := skipTestAudio(binary.LittleEndian)
	var b bytes.Buffer
	le := func(v any) { binary.Write(&b, binary.LittleEndian, v) }
	b.WriteString("RIFF")
	le(uint32(36 + len(audio) + 408))
	b.WriteString("WAVEfmt ")
	le(uint32(16))
	le([]uint16{1, 2})
	le([]uint32{skipTestRate, skipTestRate * 4})
	le([]uint16{4, 16})
	b.WriteString("data")
	le(uint32(len(audio)))
	b.Write(audio)
	b.WriteString("LIST")
	le(uint32(400))
	b.Write(bytes.Repeat([]byte{0x7f}, 400))
	return b.Bytes()
}

func skipTestAiff() []byte {
	audio := skipTestAudio(binary.BigEndian)
	var b bytes.Buffer
	be := func(v any) { binary.Write(&b, binary.BigEndian, v) }
	b.WriteString("FORM")
	be(uint32(46 + len(audio)))
	b.WriteString("AIFFCOMM")
	be(uint32(18))
	be(uint16(2))
	be(uint32(skipTestFrames))
	be(uint16(16))
	be([]uint16{0x400E, skipTestRate, 0, 0, 0}) // 44100 as an 80-bit float
	b.WriteString("SSND")
	be([]uint32{uint32(len(audio) + 8), 0, 0})
	b.Write(audio)
	return b.Bytes()
}

func TestSkip(t *testing.T) {
	inputs := []struct {
		name, format string
		content      []byte
		knownSize    bool
	}{
		{"WAV", "WAV", skipTestWav(), true},
		{"AIFF", "WAV", skipTestAiff(), true},
		{"PCM", "PCM", skipTestAudio(binary.LittleEndian), false},
	}
	skips := []struct {
		name  string
		start time.Duration
		first int // the first frame expected
	}{
		{"none", 0, 0},
		{"inside the buffer", 500 * time.Millisecond, skipTestRate / 2},
		{"past the buffer", 4 * time.Second, 4 * skipTestRate},
		{"fraction", 7*time.Second + 290*time.Millisecond, 321489},
		{"the end", 10 * time.Second, skipTestFrames},
		{"past the end", 20 * time.Second, skipTestFrames},
	}
	dir, err := os.MkdirTemp("", "foxskip")
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() {
		runtime.GC() // the decoder leaves its file open, and Windows cannot delete an open file
		time.Sleep(50 * time.Millisecond)
		os.RemoveAll(dir)
	})
	for _, in := range inputs {
		path := filepath.Join(dir, in.name)
		if err := os.WriteFile(path, in.content, 0o600); err != nil {
			t.Fatal(err)
		}
		for _, sk := range skips {
			for _, piped := range []bool{false, true} {
				name := in.name + "/" + sk.name + "/file"
				if piped {
					name = in.name + "/" + sk.name + "/pipe"
				}
				t.Run(name, func(t *testing.T) {
					d := &foxAudioDecoder.AudioDecoder{Type: in.format, Filename: path, StartTime: sk.start, DebugFunc: func(string) {},
						SampleRate: skipTestRate, BitDepth: 16, NumChannels: 2}
					if piped {
						r, w, err := os.Pipe()
						if err != nil {
							t.Fatal(err)
						}
						stdin := os.Stdin
						os.Stdin = r
						defer func() { os.Stdin = stdin; r.Close() }()
						go func() { w.Write(in.content); w.Close() }()
						d.Filename = "-"
					}
					checkSkip(t, d, sk.first, in.knownSize)
				})
			}
		}
	}
}

func checkSkip(t *testing.T, d *foxAudioDecoder.AudioDecoder, first int, knownSize bool) {
	t.Helper()
	if err := d.Initialise(); err != nil {
		t.Fatal(err)
	}
	want := skipTestFrames - first
	if knownSize && d.Size != int64(want*4) {
		t.Errorf("Size = %d, want %d", d.Size, want*4)
	}
	samples := make(chan [][]float64, 1)
	done := make(chan error, 1)
	go func() { done <- d.DecodeSamples(samples); close(samples) }()
	got := 0
	for block := range samples {
		for i, v := range block[0] {
			if want := float64(skipTestValue(first+got+i)) / 32768; v != want || block[1][i] != want {
				t.Fatalf("frame %d = %v/%v, want %v", got+i, v, block[1][i], want)
			}
		}
		got += len(block[0])
	}
	if err := <-done; err != nil {
		t.Fatal(err)
	}
	if got != want {
		t.Errorf("%d frames, want %d", got, want)
	}
}
