// Package stdoutTest checks that the library never prints to stdout: programs using it send
// their audio there, so any message would end up in front of, or in the middle of, the audio.
package stdoutTest

import (
	"bufio"
	"bytes"
	"encoding/binary"
	"fmt"
	"io"
	"math"
	"os"
	"strings"
	"testing"

	"github.com/Foxenfurter/foxAudioLib/foxAudioDecoder/foxWavReader"
	"github.com/Foxenfurter/foxAudioLib/foxPEQ"
	"github.com/Foxenfurter/foxAudioLib/foxResampler"
)

// With FAKE_SOX set the test binary stands in for a sox that fails.
func TestMain(m *testing.M) {
	if os.Getenv("FAKE_SOX") != "" {
		fmt.Fprintln(os.Stderr, "sox FAIL formats: no such file")
		os.Exit(2)
	}
	os.Exit(m.Run())
}

// printed returns whatever f writes to stdout.
func printed(t *testing.T, f func()) string {
	t.Helper()
	r, w, err := os.Pipe()
	if err != nil {
		t.Fatal(err)
	}
	real := os.Stdout
	os.Stdout = w
	func() {
		defer func() { os.Stdout = real; w.Close() }()
		f()
	}()
	text, _ := io.ReadAll(r)
	return string(text)
}

func wavHeader(dataSize uint32) []byte {
	var b bytes.Buffer
	b.WriteString("RIFF")
	binary.Write(&b, binary.LittleEndian, uint32(math.MaxUint32))
	b.WriteString("WAVEfmt ")
	for _, v := range []any{uint32(16), uint16(1), uint16(2), uint32(44100), uint32(44100 * 4), uint16(4), uint16(16)} {
		binary.Write(&b, binary.LittleEndian, v)
	}
	b.WriteString("data")
	binary.Write(&b, binary.LittleEndian, dataSize)
	b.Write(make([]byte, 8192))
	return b.Bytes()
}

func TestWavHeaderSizes(t *testing.T) {
	// 0 and MaxUint32 are what piped sources such as ffmpeg send; 1 is less than one sample.
	for _, size := range []uint32{0, 1, 8192, 0x7ffff000, math.MaxUint32} {
		var logged string
		reader := foxWavReader.WavReader{
			Input:     bufio.NewReader(bytes.NewReader(wavHeader(size))),
			DebugFunc: func(s string) { logged += s + "\n" },
		}
		if text := printed(t, func() {
			if err := reader.DecodeWavHeader(); err != nil {
				t.Errorf("size %d: %v", size, err)
			}
		}); text != "" {
			t.Errorf("size %d: printed to stdout: %q", size, text)
		}
		if (size == 0 || size == math.MaxUint32) && !strings.Contains(logged, "unknown size") {
			t.Errorf("size %d: unknown size was not logged", size)
		}
	}
}

func TestEmptyPEQ(t *testing.T) {
	for _, logger := range []func(string){nil, func(string) {}} {
		peq := foxPEQ.NewPEQFilter(44100, 15)
		peq.DebugFunc = logger
		if text := printed(t, peq.GenerateFilterImpulse); text != "" {
			t.Errorf("printed to stdout: %q", text)
		}
	}
}

func TestResamplerReportsSoxMessage(t *testing.T) {
	t.Setenv("FAKE_SOX", "1")
	exe, err := os.Executable()
	if err != nil {
		t.Fatal(err)
	}
	r := foxResampler.NewResampler()
	r.SOXPath, r.ToSampleRate = exe, 96000
	if text := printed(t, func() { _, err = r.ReadnResampleFile2Buffer("missing.wav") }); text != "" {
		t.Errorf("printed to stdout: %q", text)
	}
	if err == nil || !strings.Contains(err.Error(), "no such file") {
		t.Errorf("got error %v, want sox's message", err)
	}
}
