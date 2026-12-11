#version 300 es
precision mediump float;
precision lowp int;
in vec3 vColor; // Vertex shader'dan gelen renk
uniform int isPoint;
uniform int uIsDerivedPoint; // Türetilmiş kesişim noktası mı (dolu daire yerine halka)

out vec4 FragColor;

void main() {
 if (isPoint == 1) {// Daire yapma mantığı
  float dist = distance(gl_PointCoord, vec2(0.5));
  float alpha = 1.0 - smoothstep(0.45, 0.5, dist);
  // TÜRETİLMİŞ kesişim noktası İÇİ BOŞ halka olarak çizilir. Fark böylece
  // RENKTEN bağımsız olur: nokta seçilip turuncuya döndüğünde de, renk körü bir
  // gözde de ayırt edilir. Anlamı: "bu nokta bir YAN ÜRÜN — seçilebilir ama
  // sürüklenemez" (bkz. InputHandler::dragBlocked).
  if (uIsDerivedPoint == 1) alpha *= smoothstep(0.26, 0.31, dist);
  if (alpha < 0.1) discard;
  FragColor = vec4(vColor, alpha);
 } else { // Düz şerit (çizgi gövdesi) mantığı
  FragColor = vec4(vColor, 1.0);
 }
}