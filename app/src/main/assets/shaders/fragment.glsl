#version 300 es
precision mediump float;
precision lowp int;
in vec3 vColor; // Vertex shader'dan gelen renk
flat in highp vec2 vPointCenter;
flat in highp float vPointSize;
uniform int isPoint;
uniform int uIsDerivedPoint; // Türetilmiş kesişim noktası mı (dolu daire yerine halka)

out vec4 FragColor;

void main() {
 if (isPoint == 1) {// Daire yapma mantığı
  // gl_PointCoord KULLANILMAZ: Android emülatöründe sabit geliyor (2026-12-22) — noktalar kare görünüyor, içi boş kesişim
  // halkası bütünüyle kayboluyordu.
  float dist = distance(gl_FragCoord.xy, vPointCenter) / vPointSize;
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