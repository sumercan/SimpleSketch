// SessionRecorder — OTURUM KAYDI (2026-11-27, kayıt / yeniden oynatma).
//
// Telefonda görülen bir hata masaüstünde AYNEN yeniden üretilebilsin diye sahneyi değiştiren her JNI çağrısı (dokunma,
// mod, araç, diyalog değeri, geri al, ayarlar…) bir metin dosyasına satır satır yazılır. Dosya başında o anki sahne (JSON),
// ekran boyutu, kamera ve ayarlar durur. Masaüstü oynatıcı: tests/solver_test/test_replay.cpp (SS_REPLAY=<dosya>).
//
// Biçim (satır başına bir olay, boşlukla ayrılmış; float'lar %.9g = bit bit geri okunur, double'lar %.17g):
//   SSREC 1                         sürüm
//   PART n                          (yalnız döndürülmüş parçada) oturumun kaçıncı parçası
//   SURFACE w h                     yüzey boyutu
//   VIEW cx cy zoom                 kamera
//   SET snap ps as grid ortho cons  ayarlar (0/1)
//   MODE m · SHAPE d · SIDES n      başlangıç modu / çizim aracı / çokgen kenar sayısı
//   SCENE <json>                    başlangıç sahnesi (tek satır)
//   <olay adı> <argümanlar…>        JNI çağrıları (native-lib.cpp REC(...) satırları)
//   F                               olaydan SONRAKİ ilk kare (aradaki boş kareler yazılmaz)
//   CHK n_shape n_gc toplam         denetim noktası (oynatıcı kendi sahnesiyle karşılaştırır)
//   MARK <metin>                    kullanıcı "Hata Bildir" dedi (2026-12-01): metin = açıklama, encodeNote ile tek satır
//                                   (\\ \n \r \t \xHH kaçışları). Sahneyi DEĞİŞTİRMEZ; oynatıcı yerini raporlar /
//                                   SS_REPLAY_STOP_AT_MARK ile orada durur. Oynatıcı bilmediği satırı atlar (ileri uyum).
//
// Kayıt her sahne açılışında (dosya / otomatik kayıt / Temizle) BAŞTAN başlar: dosya tek oturumu tutar.
// Yol boşsa (setPath çağrılmadıysa) hiçbir şey yazılmaz. Tüm çağrılar sahne kilidi altında yapılır.
//
// DÖNDÜRME (2026-12-01): dosya rotateBytes()'ı (varsayılan 8 MB, kDefaultRotateBytes) aşınca bir sonraki GÜVENLİ
// karede kayıt döndürülür: mevcut dosya partPath()'e (session.ssrec → session.part1.ssrec; eskisinin üzerine) taşınır,
// yeni dosya o anki durumla başlar (PART n + başlık). En çok 2 dosya (≈ 2 × eşik). Yeni oturum (begin) eski parçayı SİLER.
// GÜVENLİ kare = parmak ekranda değil (Kotlin setFingers: DOWN…UP arası, çoklu parmak dahil) VE renderer boşta
// (GLESRenderer::isIdleForRecording: yarım seçim adımı / bekleyen diyalog / ertelenmiş işlem / yarım çoklu çizgi yok).
// Yeni parçanın başlığı sahneye ek olarak, sahne JSON'unda olmayan ama sonraki olayların sonucunu belirleyen durumu
// taşır (SCENE'den SONRA, oynatıcı uygular; eski oynatıcı bilinmeyen satır olarak atlar):
//   HIST u r / HU <json> / HR <json>   geri al / ileri al yığınları (HU = : sahnenin kendisi). Geri al yığını en yeniden
//                                      geriye kHistoryBudget bayta kadar (daha eskiye Geri Al oynatmada yeniden üretilmez)
//   SEL i k                            seçili alt parça (şekil sırası i, getSubShapes noktalar+gövdeler sırası k)
//   DBM i c çapa son · DRB i p a b taban yapışkan · DLA i p v… · DPF v…   sürükleme dal hafızası (ShapeBox drag*)
//   DCS tür i parça eksen x y · DCO o  çoklu çizginin jestler arası taşınan yakalamaları (DrawingManager::carriedSnaps)
//   DPC x y i parça                    SEÇ modunda üst üste uç döngüsü (InputHandler::pickCycle*)
#pragma once
#include <string>

class ShapeBox;
class GLESRenderer;

namespace SessionRecorder {
    void setPath(const std::string& path);
    const std::string& path();
    bool enabled();
    // Ayar / mod izleyicileri (başlıkta yazılır; ayrıca olay olarak da kaydedilir).
    struct Settings { int snap = 0, pointSnap = 1, angleSnap = 1, grid = 0, ortho = 0, showCons = 1, consMode = 0, consView = 3, mode = 0, drawShape = 1, sides = 6, w = 0, h = 0; };
    Settings& settings();
    // Yeni oturum: önceki parçayı sil, dosyayı kes, başlığı yaz.
    void begin(ShapeBox* box, GLESRenderer* r);
    // Döndürme eşiği (bayt). Testler küçültür; <= 0 → varsayılan.
    constexpr long kDefaultRotateBytes = 8L * 1024 * 1024;
    void setRotateBytes(long n);
    long rotateBytes();
    // Önceki parçanın yolu (path() "….ssrec" → "….part1.ssrec"); yol boşsa boş.
    std::string partPath();
    // Bu oturumda kaçıncı parça yazılıyor (1 = ilk; her döndürmede +1).
    int partIndex();
    // Ekrandaki parmak sayısı (Kotlin: her dokunma olayında; UI iş parçacığı — atomik, kilit gerekmez).
    void setFingers(int n);
    // Olay satırı (printf biçimi). Bir sonraki kare "F" yazar.
    void event(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
    // Her karede çağrılır: önceki karadan beri olay olduysa "F" ve denetim noktası yazar; eşik aşıldıysa ve kare
    // güvenliyse (parmak yok, r boşta) kaydı döndürür. r nullptr ise döndürme yapılmaz.
    void frame(ShapeBox* box, GLESRenderer* r);
    // Hata bildirimi işareti: "MARK <encodeNote(note)>" (sahneyi değiştirmez, "F" tetiklemez). Not en çok 4000 bayt.
    void mark(const std::string& note);
    // Açıklama metnini tek satıra güvenli kodla / çöz (\\, \n, \r, \t, diğer denetim baytları \xHH; UTF-8 aynen).
    std::string encodeNote(const std::string& note);
    std::string decodeNote(const std::string& line);
    // Oynatıcı: SCENE'den sonraki durum satırını (HIST/HU/HR/SEL/DBM/DRB/DLA/DPF/DCS/DCO/DPC) sahneye uygular. Satır bunlardan biri
    // değilse false (oynatıcı olay olarak işler). Sahne yüklenmiş ve renderer setMode / onSceneReplaced görmüş olmalı.
    bool restoreStateLine(ShapeBox* box, GLESRenderer* r, const std::string& line);
    // Sahne özeti (denetim noktası ve oynatıcı aynı işlevi kullanır).
    void summary(ShapeBox* box, int& nShape, int& nGc, double& sum);
}
