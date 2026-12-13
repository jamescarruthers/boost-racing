// Engine and tyre sounds with WebAudio: two detuned oscillators through a
// low-pass for the engine, band-passed noise for tyre squeal.
export class Sound {
  constructor() {
    this.ctx = null;
    this.muted = false;
  }

  // Must be called from a user gesture.
  unlock() {
    if (this.ctx) {
      if (this.ctx.state === 'suspended') this.ctx.resume();
      return;
    }
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return;
    const ctx = (this.ctx = new AC());
    this.master = ctx.createGain();
    this.master.gain.value = this.muted ? 0 : 0.5;
    this.master.connect(ctx.destination);

    this.filter = ctx.createBiquadFilter();
    this.filter.type = 'lowpass';
    this.filter.Q.value = 2;
    this.engineGain = ctx.createGain();
    this.engineGain.gain.value = 0;
    this.filter.connect(this.engineGain).connect(this.master);
    this.oscs = [['sawtooth', 1, 0], ['square', 0.5, 7], ['sawtooth', 2, -9]].map(([type, mul, detune]) => {
      const o = ctx.createOscillator();
      o.type = type;
      o.detune.value = detune;
      const g = ctx.createGain();
      g.gain.value = mul === 2 ? 0.25 : 0.5;
      o.connect(g).connect(this.filter);
      o.start();
      return [o, mul];
    });

    const noise = ctx.createBuffer(1, ctx.sampleRate, ctx.sampleRate);
    const data = noise.getChannelData(0);
    for (let i = 0; i < data.length; i++) data[i] = Math.random() * 2 - 1;
    const src = ctx.createBufferSource();
    src.buffer = noise;
    src.loop = true;
    const band = ctx.createBiquadFilter();
    band.type = 'bandpass';
    band.frequency.value = 1900;
    band.Q.value = 5;
    this.squeal = ctx.createGain();
    this.squeal.gain.value = 0;
    src.connect(band).connect(this.squeal).connect(this.master);
    src.start();
  }

  setMuted(m) {
    this.muted = m;
    if (this.ctx) this.master.gain.setTargetAtTime(m ? 0 : 0.5, this.ctx.currentTime, 0.05);
  }

  // Silence while paused, without losing state.
  suspend(on) {
    if (!this.ctx) return;
    if (on) this.ctx.suspend(); else this.ctx.resume();
  }

  update(rpm, throttle, slip, speed) {
    if (!this.ctx) return;
    const t = this.ctx.currentTime;
    // V8: four firing pulses per revolution.
    const f = Math.max(30, (rpm / 60) * 4) / 2;
    for (const [o, mul] of this.oscs) o.frequency.setTargetAtTime(f * mul, t, 0.03);
    this.filter.frequency.setTargetAtTime(250 + throttle * 2200 + rpm * 0.15, t, 0.05);
    this.engineGain.gain.setTargetAtTime(0.05 + throttle * 0.13, t, 0.05);
    const s = Math.min(1, Math.max(0, (slip - 0.25) / 0.6)) * Math.min(1, speed / 15);
    this.squeal.gain.setTargetAtTime(s * 0.22, t, 0.06);
  }
}
