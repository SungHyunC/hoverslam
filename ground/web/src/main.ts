// hoverslam dashboard placeholder. The live telemetry view arrives with the
// ground-station work; hs-ground will serve decoded packets over WebSocket.

const DASHBOARD_WS_PORT = 47280;

const app = document.querySelector<HTMLElement>("#app");
if (app) {
  app.innerHTML = `
    <h1>hoverslam ground station</h1>
    <p>Dashboard placeholder. Expecting hs-ground on ws://localhost:${DASHBOARD_WS_PORT}.</p>
  `;
}
