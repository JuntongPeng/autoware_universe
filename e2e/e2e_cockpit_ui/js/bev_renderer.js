// 60 FPS HTML5 Canvas BEV renderer reading mutable TypedArrays directly in requestAnimationFrame.
// Forward (ego +X) points UP on screen; Left (ego +Y) points LEFT.

export class BevRenderer {
  constructor(canvas, store, fpsEl) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d", { alpha: false });
    this.store = store;
    this.fpsEl = fpsEl;
    this.pxPerMeter = 11.5;
    this._raf = 0;
    this._frames = 0;
    this._lastFpsTs = performance.now();
    this._onResize = () => this.resize();
    window.addEventListener("resize", this._onResize);
    this.resize();
  }

  resize() {
    const rect = this.canvas.parentElement.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(200, Math.floor(rect.width));
    const h = Math.max(160, Math.floor(rect.height));
    this.canvas.width = Math.floor(w * dpr);
    this.canvas.height = Math.floor(h * dpr);
    this.w = w;
    this.h = h;
    this.dpr = dpr;
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  start() {
    const loop = (now) => {
      this.draw();
      this._frames += 1;
      if (now - this._lastFpsTs >= 1000) {
        if (this.fpsEl) {
          this.fpsEl.textContent = `${this._frames} FPS`;
        }
        this._frames = 0;
        this._lastFpsTs = now;
      }
      this._raf = requestAnimationFrame(loop);
    };
    this._raf = requestAnimationFrame(loop);
  }

  stop() {
    cancelAnimationFrame(this._raf);
    window.removeEventListener("resize", this._onResize);
  }

  // Transform ego (x fwd, y left) -> canvas (cx, cy)
  toScreen(xEgo, yEgo, ox, oy, s) {
    return [ox - yEgo * s, oy - xEgo * s];
  }

  draw() {
    const ctx = this.ctx;
    const w = this.w;
    const h = this.h;
    const s = this.pxPerMeter;
    const ox = w * 0.5;
    const oy = h * 0.72;
    const ego = this.store.ego;
    const bev = this.store.bev;
    const traj = this.store.traj;

    // Matte dark asphalt slate
    ctx.fillStyle = "#10141a";
    ctx.fillRect(0, 0, w, h);

    // Subtle concentric distance arcs (clean automotive polar range rings)
    ctx.lineWidth = 1;
    ctx.font = "10px ui-monospace, monospace";
    ctx.fillStyle = "rgba(148, 166, 184, 0.45)";
    for (const dist of [10, 20, 30, 40]) {
      ctx.strokeStyle = dist === 20 ? "rgba(120, 140, 162, 0.22)" : "rgba(120, 140, 162, 0.11)";
      ctx.beginPath();
      ctx.arc(ox, oy, dist * s, Math.PI * 0.92, Math.PI * 2.08);
      ctx.stroke();
      ctx.fillText(`${dist}m`, ox + dist * s * 0.707 + 4, oy - dist * s * 0.707);
    }

    // Subtle ego lane corridor guides (±1.75m)
    ctx.strokeStyle = "rgba(130, 152, 174, 0.14)";
    ctx.setLineDash([6, 10]);
    ctx.beginPath();
    ctx.moveTo(ox - 1.75 * s, 0);
    ctx.lineTo(ox - 1.75 * s, h);
    ctx.moveTo(ox + 1.75 * s, 0);
    ctx.lineTo(ox + 1.75 * s, h);
    ctx.stroke();
    ctx.setLineDash([]);

    const cosY = Math.cos(ego.yaw);
    const sinY = Math.sin(ego.yaw);

    // 1. Odom trail (world -> ego)
    if (bev.trailCount > 1) {
      ctx.strokeStyle = "rgba(126, 164, 198, 0.45)";
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (let i = 0; i < bev.trailCount; i++) {
        const dx = bev.trailXY[i * 2] - ego.x;
        const dy = bev.trailXY[i * 2 + 1] - ego.y;
        const xe = dx * cosY + dy * sinY;
        const ye = -dx * sinY + dy * cosY;
        const [px, py] = this.toScreen(xe, ye, ox, oy, s);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }

    // 2. Decimated LiDAR cloud (already in ego frame)
    const nLidar = bev.lidarCount;
    for (let i = 0; i < nLidar; i++) {
      const b = i * 3;
      const xe = bev.lidarXYZ[b];
      const ye = bev.lidarXYZ[b + 1];
      const inten = bev.lidarInt[i];
      const [px, py] = this.toScreen(xe, ye, ox, oy, s);
      if (px < -4 || px > w + 4 || py < -4 || py > h + 4) continue;
      if (inten >= 235) ctx.fillStyle = "rgba(232, 238, 246, 0.88)";
      else if (inten >= 160) ctx.fillStyle = "rgba(122, 178, 210, 0.62)";
      else ctx.fillStyle = "rgba(88, 112, 134, 0.36)";
      ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
    }

    // 3. E2E trajectory ribbon + Shadow divergence corridor (world -> ego)
    if (traj.count >= 2) {
      const pts = [];
      for (let i = 0; i < traj.count; i++) {
        const b = i * 5;
        const dx = traj.points[b] - ego.x;
        const dy = traj.points[b + 1] - ego.y;
        const xe = dx * cosY + dy * sinY;
        const ye = -dx * sinY + dy * cosY;
        const [px, py] = this.toScreen(xe, ye, ox, oy, s);
        pts.push([px, py, traj.points[b + 3]]);
      }

      // Shadow corridor fill
      const halfW = (traj.shadowDiverged ? 1.5 : 1.0) * s;
      ctx.fillStyle = traj.shadowDiverged
        ? "rgba(235, 162, 46, 0.22)"
        : ego.supervisorState === 4
          ? "rgba(218, 68, 56, 0.16)"
          : "rgba(44, 172, 122, 0.14)";
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const [px, py] = pts[i];
        if (i === 0) ctx.moveTo(px - halfW, py);
        else ctx.lineTo(px - halfW, py);
      }
      for (let i = pts.length - 1; i >= 0; i--) {
        const [px, py] = pts[i];
        ctx.lineTo(px + halfW, py);
      }
      ctx.closePath();
      ctx.fill();

      // Velocity-colored centerline segments
      ctx.lineWidth = 3.5;
      ctx.lineCap = "round";
      for (let i = 0; i < pts.length - 1; i++) {
        const v = pts[i][2];
        if (ego.supervisorState === 4) ctx.strokeStyle = "#de4e42";
        else if (traj.shadowDiverged) ctx.strokeStyle = "#f0a52d";
        else if (v > 7.0) ctx.strokeStyle = "#2bb67e";
        else if (v > 3.0) ctx.strokeStyle = "#28a2d0";
        else ctx.strokeStyle = "#e09d38";
        ctx.beginPath();
        ctx.moveTo(pts[i][0], pts[i][1]);
        ctx.lineTo(pts[i + 1][0], pts[i + 1][1]);
        ctx.stroke();
      }

      // Waypoint dots
      ctx.fillStyle = "#e8eff6";
      for (let i = 0; i < pts.length; i++) {
        ctx.beginPath();
        ctx.arc(pts[i][0], pts[i][1], 2.2, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 4. Radar Doppler targets + velocity arrows (ego frame)
    for (let i = 0; i < bev.radarCount; i++) {
      const b = i * 5;
      const rx = bev.radarData[b];
      const ry = bev.radarData[b + 1];
      const rvx = bev.radarData[b + 2];
      const rvy = bev.radarData[b + 3];
      const [px, py] = this.toScreen(rx, ry, ox, oy, s);
      const [tx, ty] = this.toScreen(rx + rvx * 0.55, ry + rvy * 0.55, ox, oy, s);
      const closing = rx > 0 && rx < 16 && Math.abs(ry) < 2.1 && rvx < -1.0;

      ctx.strokeStyle = closing ? "#e44c40" : "#34a6d8";
      ctx.fillStyle = closing ? "#e44c40" : "#34a6d8";
      ctx.lineWidth = closing ? 2.5 : 1.8;

      ctx.beginPath();
      ctx.arc(px, py, closing ? 5.5 : 4.2, 0, Math.PI * 2);
      ctx.fill();

      ctx.beginPath();
      ctx.moveTo(px, py);
      ctx.lineTo(tx, ty);
      ctx.stroke();

      // Arrowhead
      const ang = Math.atan2(ty - py, tx - px);
      if (Math.hypot(tx - px, ty - py) > 4) {
        ctx.beginPath();
        ctx.moveTo(tx, ty);
        ctx.lineTo(tx - 6 * Math.cos(ang - 0.5), ty - 6 * Math.sin(ang - 0.5));
        ctx.lineTo(tx - 6 * Math.cos(ang + 0.5), ty - 6 * Math.sin(ang + 0.5));
        ctx.closePath();
        ctx.fill();
      }
    }

    // 5. AEB / Radar TTC forward warning arc
    const minTtc = Math.min(ego.aebTtcS, ego.radarTtcS);
    if (minTtc < 3.0) {
      const r = Math.min(26, Math.max(5.5, minTtc * 5.0)) * s;
      ctx.strokeStyle = minTtc < 1.3 ? "rgba(228, 76, 64, 0.92)" : "rgba(240, 165, 45, 0.85)";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.arc(ox, oy, r, Math.PI * 1.25, Math.PI * 1.75);
      ctx.stroke();
      ctx.fillStyle = "#ffe8e4";
      ctx.font = "bold 11px ui-monospace, monospace";
      ctx.fillText(`TTC ${minTtc.toFixed(2)}s`, ox - 32, oy - r - 8);
    }

    // 6. Ego vehicle silhouette (4.6m x 1.9m)
    const carL = 4.6 * s;
    const carW = 1.9 * s;
    ctx.save();
    ctx.translate(ox, oy);
    ctx.fillStyle = "#1f2936";
    ctx.strokeStyle =
      ego.supervisorState === 4 ? "#de4e42"
      : ego.supervisorState === 3 ? "#2bb67e"
      : ego.supervisorState === 2 ? "#f0a52d"
      : "#7b93ad";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(-carW * 0.5, -carL * 0.65, carW, carL, 6);
    ctx.fill();
    ctx.stroke();

    // Windshield
    ctx.fillStyle = "#2b3b4e";
    ctx.fillRect(-carW * 0.36, -carL * 0.36, carW * 0.72, carL * 0.22);

    // Front steerable wheels
    ctx.fillStyle = "#95aac0";
    for (const wx of [-carW * 0.52, carW * 0.52]) {
      ctx.save();
      ctx.translate(wx, -carL * 0.35);
      ctx.rotate(-ego.steerRad);
      ctx.fillRect(-2.5, -7, 5, 14);
      ctx.restore();
    }

    // Brake / Hazard tail strip
    if (ego.brakePct > 15 || ego.supervisorState === 4) {
      ctx.fillStyle = "#e44c40";
      ctx.fillRect(-carW * 0.42, carL * 0.30, carW * 0.84, 4);
    }
    ctx.restore();
  }
}
