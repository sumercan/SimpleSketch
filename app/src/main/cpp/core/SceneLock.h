#ifndef SIMPLE_SKETCH_SCENELOCK_H
#define SIMPLE_SKETCH_SCENELOCK_H

#include <mutex>

// Sahnenin (ShapeBox + renderer state'i) TEK kilidi.
//
// Üç thread sahneye dokunuyor: UI (dokunma, onPause'daki kayıt, kısıtlama listesi),
// GL (render, queueEvent ile gelen Geri Al/Sil/Temizle) ve aralarında JNI. Eskiden
// renderer'ın kendi `renderMutex`'i yalnızca dokunma ile render'ın BİR KISMINI
// koruyordu: queueEvent komutları, processPendingUpdates (çözücü) ve UI'dan gelen
// kayıt/liste okumaları kilitsizdi — Geri Al tüm şekilleri silerken dokunma aynı
// listeyi tarayabiliyordu (2026-10-07 incelemesi).
//
// Kilit renderer'ın DIŞINDA durur, çünkü renderer her yüzey oluşumunda yeniden
// yaratılıyor (onSurfaceCreated): JNI katmanı g_renderer'ı okumadan ÖNCE bu kilidi
// almalı ki silinmekte olan bir renderer'a girilmesin.
//
// Recursive: JNI giriş noktası kilidi alıp kendisi de kilitleyen renderer
// metotlarını (zoomToFit, handleTouch…) çağırıyor.
inline std::recursive_mutex& sceneMutex() {
    static std::recursive_mutex m;
    return m;
}

using SceneLock = std::lock_guard<std::recursive_mutex>;

#endif // SIMPLE_SKETCH_SCENELOCK_H
