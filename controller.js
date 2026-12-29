// Edit this function to supply your own feedback controller. Units are SI
// except for position_mm and velocity_mm_s. This script runs locally.
// Row order is X+, X-, Y+, Y-, Z+, Z-. The +/- labels identify locations.
function userController({ time_s, position_mm, velocity_mm_s, center_mT_A }) {
  const z = position_mm[2],
    vz = velocity_mm_s[2];
  const target = 0.62 * Math.sin(1.2 * time_s);
  const common = [0.52, 0.3, 0.28].map((b, i) =>
    center_mT_A[i] ? b / center_mT_A[i] : 0,
  );
  const differential = [
    0.86 * Math.cos(0.74 * time_s),
    1.12 * Math.sin(0.74 * time_s),
    1.3 * (target - z) - 0.09 * vz,
  ];
  return Microrobot.mix(common, differential).map((v) =>
    Math.max(-2, Math.min(2, v)),
  );
}
if (typeof module !== "undefined") module.exports = { userController };
