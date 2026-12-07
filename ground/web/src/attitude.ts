// Attitude indicator: the vehicle axis drawn in two side views (east-up and
// north-up) with the tilt about each horizontal axis, plus the gimbal angles.

export function drawAttitude(
  canvas: HTMLCanvasElement,
  tiltXDeg: number,
  tiltYDeg: number,
  gimbalDeg: [number, number],
): void {
  const g = canvas.getContext("2d");
  if (!g) return;
  const w = canvas.width;
  const h = canvas.height;
  g.clearRect(0, 0, w, h);
  g.font = "11px system-ui, sans-serif";
  g.textAlign = "center";
  const views: [string, number, number][] = [
    // Tilt about world y moves the nose toward +x (east).
    ["east-up", tiltYDeg, gimbalDeg[1]],
    // Tilt about world x moves the nose toward -y; draw north to the right.
    ["north-up", -tiltXDeg, -gimbalDeg[0]],
  ];
  views.forEach(([name, tilt, gimbal], i) => {
    const cx = w / 4 + (i * w) / 2;
    const cy = h / 2 + 4;
    g.strokeStyle = "#26313d";
    g.beginPath();
    g.arc(cx, cy, 40, 0, Math.PI * 2);
    g.moveTo(cx, cy - 46);
    g.lineTo(cx, cy + 46);
    g.stroke();
    g.save();
    g.translate(cx, cy);
    g.rotate((tilt * Math.PI) / 180);
    // Body.
    g.fillStyle = "#c9d1d9";
    g.fillRect(-5, -34, 10, 60);
    g.beginPath();
    g.moveTo(-5, -34);
    g.lineTo(0, -44);
    g.lineTo(5, -34);
    g.fill();
    // Engine plume along the gimbaled thrust line.
    g.translate(0, 26);
    g.rotate((-gimbal * Math.PI) / 180);
    g.fillStyle = "#ffb347";
    g.beginPath();
    g.moveTo(-4, 0);
    g.lineTo(0, 18);
    g.lineTo(4, 0);
    g.fill();
    g.restore();
    g.fillStyle = "#8b98a5";
    g.fillText(name, cx, 16);
    g.fillStyle = "#d6dde4";
    g.fillText(`${tilt.toFixed(2)}°`, cx, h - 22);
    g.fillStyle = "#8b98a5";
    g.fillText(`gimbal ${gimbal.toFixed(2)}°`, cx, h - 8);
  });
}
