// Runs in the page's AudioContext at whatever rate the device uses, and resamples the mic to
// 16 kHz mono int16 itself (a context forced to 16 kHz can't take a mic stream in every
// browser). A one-pole low-pass keeps the downsampling from aliasing, linear interpolation picks
// the samples. Posts 512-sample frames: Silero VAD's window, so the server never re-slices.
const OUT_RATE = 16000;
const FRAME = 512;

class MicFrames extends AudioWorkletProcessor {
  constructor() {
    super();
    this.step = sampleRate / OUT_RATE;          // input samples per output sample
    // Low-pass around 7 kHz before decimating.
    this.alpha = 1 - Math.exp(-2 * Math.PI * 7000 / sampleRate);
    this.lp = 0;
    this.prev = 0;
    this.pos = 0;                                // where the next output sample falls, in input samples
    this.buf = new Int16Array(FRAME);
    this.n = 0;
  }

  push(s) {
    const v = Math.max(-1, Math.min(1, s));
    this.buf[this.n++] = v < 0 ? v * 0x8000 : v * 0x7fff;
    if (this.n === FRAME) {
      this.port.postMessage(this.buf.buffer, [this.buf.buffer]);
      this.buf = new Int16Array(FRAME);
      this.n = 0;
    }
  }

  process(inputs) {
    const ch = inputs[0] && inputs[0][0];
    if (!ch) return true;
    for (let i = 0; i < ch.length; i++) {
      this.lp += this.alpha * (ch[i] - this.lp);
      const cur = this.lp;
      // Emit every output sample that falls between the previous input sample and this one.
      while (this.pos <= 1) {
        this.push(this.prev + (cur - this.prev) * this.pos);
        this.pos += this.step;
      }
      this.pos -= 1;
      this.prev = cur;
    }
    return true;
  }
}
registerProcessor('mic-frames', MicFrames);
