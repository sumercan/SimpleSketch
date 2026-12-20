#include <jni.h>
#include "core/GLES_Renderer.h"
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#include "Utils.h"
#include <mutex>
#include "core/SceneLock.h"
#include <vector>
#include "ShapeBox.h"
#include "JsonSerializer.h"
#include "storage/SessionRecorder.h"
#include "storage/DxfExporter.h"
#include "utils/Lang.h"

// Oturum kaydı (storage/SessionRecorder.h): sahneyi değiştiren her çağrı, çağrıdan ÖNCE yazılır (çökmede suçlu dosyada).
#define REC(...) SessionRecorder::event(__VA_ARGS__)
static bool g_recBegun = false;   // kayıt bu sahne için başladı mı (açılış / dosya / Temizle yeniden başlatır)

ShapeBox* g_shapeBox = nullptr;
GLESRenderer* g_renderer = nullptr;

// Sahneye dokunan HER JNI giriş noktası önce sahne kilidini alır (bkz.
// core/SceneLock.h) — g_renderer'ı okumadan ÖNCE, çünkü onSurfaceCreated onu
// silip yeniden yaratıyor. İstisnalar: initAssetManager ve loadProject (yalnızca
// doğrulayıp g_loadMutex altında kuyruğa alır; 16 MB'lık bir dosyayı ayrıştırırken
// render'ı bekletmesin).
//
// Kilit sırası HER ZAMAN sahne → g_loadMutex (onDrawFrame, saveProject).

// Pending load state — veriyi main thread'de depola, GL thread'inde işle
static std::string g_pendingLoadData;
static bool g_hasPendingLoad = false;
static std::mutex g_loadMutex;

// Sahnenin en son DİSKTEKİ hali (açılıştan sonraki ya da son başarılı kayıt).
// isSceneDirty bununla kıyaslar: değişmemiş bir proje onPause'da yeniden yazılmaz.
// Sahne kilidi altında okunur/yazılır.
static std::string g_persistedData;

// ShapeBox'ı güvenli bir şekilde döndüren yardımcı fonksiyon
ShapeBox* getShapeBox() {
    if (g_shapeBox == nullptr) {
        g_shapeBox = new ShapeBox();
    }
    return g_shapeBox;
}

// Global asset manager pointer'ımız.
AAssetManager* globalAssetManager = nullptr;



// Ekran ilk oluştuğunda çalışır
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_onSurfaceCreated(JNIEnv *env, jobject obj) {
    SceneLock lock(sceneMutex());
    REC("CREATED");
    // 1. Eğer halihazırda bir renderer varsa, önce onu temizle ve sil
    if (g_renderer != nullptr) {
        g_renderer->setReady(false); // Önce çizimi durdur
        delete g_renderer;     // C++ nesnesini bellekten sil
        g_renderer = nullptr;
    }
    // 2. Şimdi tertemiz yeni bir başlangıç yap
    g_renderer = new GLESRenderer(globalAssetManager, getShapeBox());
    g_renderer->setReady(false); // Yeni renderer henüz hazır değil

    g_renderer->onSurfaceCreated();
}

// Ekran boyutu değiştiğinde (yan çevirme vb.) çalışır
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_onSurfaceChanged(JNIEnv *env, jobject obj, jint width, jint height) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().w = width; SessionRecorder::settings().h = height; REC("SURFACE %d %d", (int)width, (int)height);
    if(g_renderer == nullptr) return;
    g_renderer->setReady(false);
    g_renderer->onSurfaceChanged(width, height);

    // Şekilleri SADECE BURADA (Boyutlar kesinleşince) reinit yap
    getShapeBox()->reloadGPU();

    g_renderer->setReady(true); // Artık çizim başlayabilir
    LOGD("Ekran Döndürüldü.");
}

// Her karede (saniyede 60 kez) çalışır
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_onDrawFrame(JNIEnv *env, jobject obj) {
    SceneLock lock(sceneMutex());
    BasicShape::flushDeferredGPUDeletes();   // yıkıcıların biriktirdiği VAO / VBO'lar (GL thread)
    bool justLoaded = false;
    {
        std::lock_guard<std::mutex> lock(g_loadMutex);
        if (g_hasPendingLoad) {
            // recalculate=true: dosya/otomatik kayıt açılırken kısıtlamalar bir kez
            // yeniden çözülür (kullanıcı isteği 2026-09-03). Burası HER İKİ açılış
            // yolunun da (menüden dosya açma ve başlangıçtaki autosave geri yükleme)
            // tek boğaz noktası — GL context'i kesinlikle geçerli.
            getShapeBox()->load(g_pendingLoadData, /*recalculate=*/true);
            getShapeBox()->reloadGPU();
            if (g_renderer != nullptr) g_renderer->onSceneReplaced();
            // Açılıştaki Yeniden Hesapla'dan SONRAKİ hal: kullanıcı hiçbir şey
            // değiştirmezse dosya olduğu gibi kalır.
            g_persistedData = getShapeBox()->save();
            g_pendingLoadData.clear();
            g_hasPendingLoad = false;
            justLoaded = true;
        }
    }
    // Açılan çizimi ekrana sığdır (kullanıcı isteği 2026-09-03). g_loadMutex
    // bırakıldıktan sonra: o kilidi gereğinden uzun tutmayalım.
    if (justLoaded && g_renderer != nullptr) {
        g_renderer->zoomToFit();
    }
    // Oturum kaydı: dosya açılınca (yeniden hesaplanmış + ekrana sığdırılmış hâliyle) ya da ilk karede BAŞTAN başlar.
    if (SessionRecorder::enabled() && (justLoaded || !g_recBegun)) {
        SessionRecorder::begin(getShapeBox(), g_renderer);
        g_recBegun = true;
    }
    if (g_renderer != nullptr) {
        g_renderer->render();
    }
    SessionRecorder::frame(getShapeBox(), g_renderer);   // eşik aşıldıysa güvenli karede kaydı döndürür
}

// Asset manager köprü fonksiyon
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_initAssetManager(JNIEnv *env, jobject obj, jobject assetManager) {
    globalAssetManager = AAssetManager_fromJava(env, assetManager);
    if(globalAssetManager == nullptr){
        LOGE("Asset manager null.");
        return;
    }
    LOGD("Asset manager null değil.");
}

// Kontlin tarafından ekrana dokunma verilerini al.
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_handleTouch(JNIEnv *env, jobject obj, jint action, jfloat x, jfloat y) {
    SceneLock lock(sceneMutex());
    REC("T %d %.9g %.9g", (int)action, x, y);
    if(g_renderer == nullptr) return;
    g_renderer->handleTouch(action, x, y);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_cancelActiveGesture(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("CANCEL");
    if (g_renderer == nullptr) return;
    g_renderer->cancelActiveGesture();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_deselectAll(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("DESELECT");
    if (g_renderer == nullptr) return;
    g_renderer->deselectAll();
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_wasLastTouchMiss(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return JNI_FALSE;
    return g_renderer->getLastTouchWasMiss() ? JNI_TRUE : JNI_FALSE;
}

// Çekirdekten gelen metinlerin dili (uyarılar, Özellikler paneli, kısıt listesi, ölçü başlıkları).
// "tr" → Türkçe, başka her şey → İngilizce. Global bir bayrak; sahne kilidi gerekmez.
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setLanguage(JNIEnv *env, jobject thiz, jstring code) {
    const char* c = env->GetStringUTFChars(code, nullptr);
    lang::current() = (c && std::string(c) == "tr") ? lang::Language::Turkish : lang::Language::English;
    if (c) env->ReleaseStringUTFChars(code, c);
}

extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_getConstraintWarning(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return env->NewStringUTF("");
    return env->NewStringUTF(g_renderer->consumeConstraintWarning().c_str());
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_hasPendingDimensionRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return JNI_FALSE;
    return g_renderer->hasPendingDimensionRequest() ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT jdouble JNICALL
Java_com_ms_simplesketch_NativeLib_getPendingDimensionDefaultValue(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return 0.0f;
    return g_renderer->getPendingDimensionDefaultValue();
}

extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_getPendingDimensionTitle(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return env->NewStringUTF("");
    return env->NewStringUTF(g_renderer->getPendingDimensionTitle().c_str());
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_isPendingScaleRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return JNI_FALSE;
    return g_renderer->isPendingScaleRequest() ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_applyScaleValue(JNIEnv *env, jobject thiz, jdouble value, jboolean copy) {
    SceneLock lock(sceneMutex());
    REC("SCALE %.17g %d", value, copy == JNI_TRUE ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->applyScaleValue(value, copy == JNI_TRUE);
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_isPendingRotateRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return JNI_FALSE;
    return g_renderer->isPendingRotateRequest() ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_applyRotateValue(JNIEnv *env, jobject thiz, jdouble angle,
                                                    jint count, jboolean fullCircle) {
    SceneLock lock(sceneMutex());
    REC("ROTATE %.17g %d %d", angle, (int)count, fullCircle == JNI_TRUE ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->applyRotateValue(angle, (int)count, fullCircle == JNI_TRUE);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_applyDimensionValue(JNIEnv *env, jobject thiz, jdouble value) {
    SceneLock lock(sceneMutex());
    REC("DIM %.17g", value);
    if (g_renderer == nullptr) return;
    g_renderer->applyDimensionValue(value);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_cancelDimensionRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("DIMCANCEL");
    if (g_renderer == nullptr) return;
    g_renderer->cancelDimensionRequest();
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_hasPendingFixedPointRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return JNI_FALSE;
    return g_renderer->hasPendingFixedPointRequest() ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT jdouble JNICALL
Java_com_ms_simplesketch_NativeLib_getPendingFixedPointDefaultX(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return 0.0f;
    return g_renderer->getPendingFixedPointDefaultX();
}

extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_getPendingFixedPointLabel(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return env->NewStringUTF("");
    return env->NewStringUTF(g_renderer->getPendingFixedPointLabel().c_str());
}

extern "C"
JNIEXPORT jdouble JNICALL
Java_com_ms_simplesketch_NativeLib_getPendingFixedPointDefaultY(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return 0.0f;
    return g_renderer->getPendingFixedPointDefaultY();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_applyFixedPointValue(JNIEnv *env, jobject thiz, jdouble x, jdouble y) {
    SceneLock lock(sceneMutex());
    REC("FIXED %.17g %.17g", x, y);
    if (g_renderer == nullptr) return;
    g_renderer->applyFixedPointValue(x, y);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_cancelFixedPointRequest(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("FIXEDCANCEL");
    if (g_renderer == nullptr) return;
    g_renderer->cancelFixedPointRequest();
}

extern "C"
JNIEXPORT jint JNICALL
Java_com_ms_simplesketch_NativeLib_hitTestDimensionAt(JNIEnv *env, jobject thiz, jfloat x, jfloat y) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return -1;
    return g_renderer->hitTestDimensionAt(x, y);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_beginDimensionDrag(JNIEnv *env, jobject thiz, jint gcIndex) {
    SceneLock lock(sceneMutex());
    REC("DDBEGIN %d", (int)gcIndex);
    if (g_renderer == nullptr) return;
    g_renderer->beginDimensionDrag(gcIndex);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_updateDimensionDrag(JNIEnv *env, jobject thiz, jfloat x, jfloat y) {
    SceneLock lock(sceneMutex());
    REC("DDMOVE %.9g %.9g", x, y);
    if (g_renderer == nullptr) return;
    g_renderer->updateDimensionDrag(x, y);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_endDimensionDrag(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("DDEND");
    if (g_renderer == nullptr) return;
    g_renderer->endDimensionDrag();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_beginDimensionEdit(JNIEnv *env, jobject thiz, jint gcIndex) {
    SceneLock lock(sceneMutex());
    REC("DEDIT %d", (int)gcIndex);
    if (g_renderer == nullptr) return;
    g_renderer->beginDimensionEdit(gcIndex);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_handleZoom(JNIEnv* env, jobject thiz,
        jfloat focalX, jfloat focalY, jfloat scale_factor) {
    SceneLock lock(sceneMutex());
    REC("ZOOM %.9g %.9g %.9g", focalX, focalY, scale_factor);
    if(g_renderer == nullptr) return;
    g_renderer->handleZoom(focalX, focalY, scale_factor);
}
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setMode(JNIEnv *env, jobject thiz, jint mode) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().mode = mode; REC("MODE %d", (int)mode);
    if(g_renderer == nullptr) return;
    g_renderer->setMode(mode);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setModeKeepSelection(JNIEnv *env, jobject thiz, jint mode) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().mode = mode; REC("MODEKEEP %d", (int)mode);
    if(g_renderer == nullptr) return;
    g_renderer->setMode(mode, /*clearSelections=*/false);
}
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setDrawShape(JNIEnv *env, jobject thiz, jint shape) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().drawShape = shape; REC("SHAPE %d", (int)shape);
    if(g_renderer == nullptr) return;
    g_renderer->setDrawShape(static_cast<DrawShape>(shape));
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setPolygonSides(JNIEnv *env, jobject thiz, jint sides) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().sides = sides; REC("SIDES %d", (int)sides);
    if(g_renderer == nullptr) return;
    g_renderer->setPolygonSides(sides);
}

extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_saveProject(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    // Yükleme GL thread'inde bir sonraki karede uygulanır. Arada kayıt istenirse
    // (ör. dosya açılır açılmaz uygulamadan çıkılınca onPause'daki otomatik kayıt)
    // sahne henüz ESKİ çizimdir — onu yeni dosyanın üzerine yazmak dosyayı silerdi.
    // Bekleyen veri, o an kaydedilmesi gereken doğru içeriktir.
    std::string data;
    {
        std::lock_guard<std::mutex> lock(g_loadMutex);
        if (g_hasPendingLoad) data = g_pendingLoadData;
    }
    if (data.empty()) data = getShapeBox()->save();
    return env->NewStringUTF(data.c_str());
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_loadProject(JNIEnv *env, jobject thiz, jstring data) {
    // Veri kullanıcının seçtiği HERHANGİ bir dosyadan gelebilir: önce burada,
    // eşzamanlı olarak denetlenir (bkz. JsonSerializer::validate). Geçersizse
    // hiçbir şey kuyruğa alınmaz ve false döner — çağıran bu dosyayı mevcut
    // proje YAPMAMALI.
    if (data == nullptr) return JNI_FALSE;
    const char* nativeString = env->GetStringUTFChars(data, nullptr);
    if (nativeString == nullptr) return JNI_FALSE;   // OutOfMemoryError beklemede
    std::string str(nativeString);
    env->ReleaseStringUTFChars(data, nativeString);

    if (!JsonSerializer::validate(str)) return JNI_FALSE;
    {
        std::lock_guard<std::mutex> lock(g_loadMutex);
        g_pendingLoadData = std::move(str);
        g_hasPendingLoad = true;
    }
    return JNI_TRUE;
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_isSceneDirty(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    {
        std::lock_guard<std::mutex> loadLock(g_loadMutex);
        if (g_hasPendingLoad) return JNI_FALSE;   // dosya yeni açıldı, henüz değişmedi
    }
    return getShapeBox()->save() != g_persistedData ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_markPersisted(JNIEnv *env, jobject thiz, jstring data) {
    SceneLock lock(sceneMutex());
    if (data == nullptr) return;
    const char* chars = env->GetStringUTFChars(data, nullptr);
    if (chars == nullptr) return;
    g_persistedData = chars;
    env->ReleaseStringUTFChars(data, chars);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_clearProject(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    getShapeBox()->clear();
    getShapeBox()->pushState();
    if (g_renderer != nullptr) {
        g_renderer->onSceneReplaced();
        g_renderer->resetView();
    }
    SessionRecorder::begin(getShapeBox(), g_renderer);   // Temizle: yeni oturum kaydı
    g_recBegun = true;
}

// ── Kısıtlama Listesi paneli ────────────────────────────────────────────────
// Satır biçimi ConstraintList.h'de belgeli: kind|index|iconKey|label|hidden
extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_getConstraintList(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    return env->NewStringUTF(getShapeBox()->constraintListText().c_str());
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setConstraintHidden(JNIEnv *env, jobject thiz,
                                                      jchar kind, jint index, jboolean hidden) {
    SceneLock lock(sceneMutex());
    REC("HIDE %d %d %d", (int)kind, (int)index, hidden == JNI_TRUE ? 1 : 0);
    // Gizleme yalnızca GÖRSEL: çözücü çalıştırılmaz, geçmişe adım eklenmez.
    getShapeBox()->setConstraintHidden((char)kind, (int)index, hidden == JNI_TRUE);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setAllConstraintsHidden(JNIEnv *env, jobject thiz, jboolean hidden) {
    SceneLock lock(sceneMutex());
    REC("HIDEALL %d", hidden == JNI_TRUE ? 1 : 0);
    getShapeBox()->setAllConstraintsHidden(hidden == JNI_TRUE);
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_removeConstraintAt(JNIEnv *env, jobject thiz,
                                                     jchar kind, jint index) {
    SceneLock lock(sceneMutex());
    REC("RMCON %d %d", (int)kind, (int)index);
    // Silme GEOMETRİYİ değiştirebilir (kısıtlama kalkınca çözücü yeniden dengeler),
    // bu yüzden GPU tazelenir ve geçmişe bir adım eklenir.
    bool ok = getShapeBox()->removeConstraintFromList((char)kind, (int)index);
    if (ok) {
        if (g_renderer != nullptr) getShapeBox()->reloadGPU();
        getShapeBox()->pushState();
    }
    return ok ? JNI_TRUE : JNI_FALSE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_selectShapesOfConstraint(JNIEnv *env, jobject thiz,
                                                           jchar kind, jint index) {
    SceneLock lock(sceneMutex());
    REC("SELCON %d %d", (int)kind, (int)index);
    getShapeBox()->selectShapesOfConstraint((char)kind, (int)index);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_recalculateAll(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("RECALC");
    // "Yeniden Hesapla" menü komutu. GL thread'inden (queueEvent) çağrılır — geometri
    // değiştiği için tamponlar da tazelenmeli; pushState geçmişe bir adım ekler ki
    // kullanıcı Geri Al ile önceki hale dönebilsin.
    getShapeBox()->recalculateAll();
    if (g_renderer != nullptr) getShapeBox()->reloadGPU();
    getShapeBox()->pushState();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_zoomToFit(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("FIT");
    // "Ekrana Sığdır" menü komutu. Kayıtlı bir proje AÇILIRKEN zaten otomatik
    // çalışıyor (bkz. onDrawFrame); bu, kullanıcının istediği an tekrar
    // çağırabilmesi için. Yalnızca KAMERAYI oynatır — geometri değişmediği için
    // ne reloadGPU ne pushState gerekir (Geri Al'a bir adım eklemek de yanlış
    // olurdu: kaydırma/yakınlaştırma geçmişe girmiyor).
    if (g_renderer != nullptr) g_renderer->zoomToFit();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setBottomInset(JNIEnv *env, jobject thiz, jfloat px) {
    SceneLock lock(sceneMutex());
    if (g_renderer == nullptr) return;
    REC("INSET %.9g %.9g", g_renderer->getBottomInset(), px);
    g_renderer->setBottomInset(px);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_deleteSelected(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("DELETE");
    getShapeBox()->deleteSelected();
    if (g_renderer != nullptr) {
        getShapeBox()->reloadGPU();
        g_renderer->onSceneReplaced();
    }
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_isTouchOnEmptyCanvas(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    return g_renderer != nullptr && g_renderer->isTouchOnEmptyCanvas() ? JNI_TRUE : JNI_FALSE;
}

// Basılı tutma menüsü: 1 = geri alınabilir, 2 = yinelenebilir, 4 = seçili şekil var.
extern "C"
JNIEXPORT jint JNICALL
Java_com_ms_simplesketch_NativeLib_getEditState(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    ShapeBox* box = getShapeBox();
    int state = (box->history.undoStack.size() > 1 ? 1 : 0) | (box->history.redoStack.empty() ? 0 : 2);
    for (auto* s : box->shapes) if (s->isSelected()) { state |= 4; break; }
    return state;
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_toggleConstructionSelected(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    // Seçim yoksa false: çağıran (çizim şeridinin ilk düğmesi) o zaman çizim modunu değiştirir.
    bool any = false;
    for (auto* sh : getShapeBox()->shapes) any = any || sh->isSelected();
    if (!any) return JNI_FALSE;
    REC("CONSTR");
    // Yalnızca bir bool bayrağı ters çevirir (render'da uniform ile okunur) —
    // geometri/VAO/VBO değişmediğinden deleteSelected'ın aksine reloadGPU GEREKMEZ.
    getShapeBox()->toggleConstructionSelected();
    return JNI_TRUE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setConstructionMode(JNIEnv *env, jobject thiz, jboolean on) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().consMode = on ? 1 : 0; REC("CONSMODE %d", on ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->setConstructionMode(on);
}

extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_getSelectedShapeInfo(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    return env->NewStringUTF(getShapeBox()->getSelectedShapeInfo().c_str());
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_undoProject(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("UNDO");
    getShapeBox()->undo();
    if (g_renderer != nullptr) g_renderer->onSceneReplaced();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_redoProject(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    REC("REDO");
    getShapeBox()->redo();
    if (g_renderer != nullptr) g_renderer->onSceneReplaced();
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setShowConstruction(JNIEnv *env, jobject thiz, jboolean show) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().showCons = show ? 1 : 0; REC("SHOWCONS %d", show ? 1 : 0);
    // Bayrak RENDERER'da değil ShapeBox/Shape'te durur: görünürlük hit-test'i de
    // etkiliyor ve o yol renderer'ı görmüyor (bkz. Shape::showConstruction). Bu
    // yüzden g_renderer null olsa da çalışır.
    getShapeBox()->setShowConstruction(show);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setSnapEnabled(JNIEnv *env, jobject thiz, jboolean enabled) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().snap = enabled ? 1 : 0; REC("SNAP %d", enabled ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->setSnapEnabled(enabled);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setSnapTypes(JNIEnv *env, jobject thiz,
                                                jboolean pointSnap, jboolean angleSnap) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().pointSnap = pointSnap ? 1 : 0; SessionRecorder::settings().angleSnap = angleSnap ? 1 : 0; REC("SNAPTYPES %d %d", pointSnap ? 1 : 0, angleSnap ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->setSnapTypes(pointSnap, angleSnap);
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setGridEnabled(JNIEnv *env, jobject thiz, jboolean enabled) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().grid = enabled ? 1 : 0; REC("GRID %d", enabled ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->setGridEnabled(enabled);
}

extern "C"
JNIEXPORT jboolean JNICALL
Java_com_ms_simplesketch_NativeLib_getRulerView(JNIEnv *env, jobject thiz, jdoubleArray out) {
    double v[5];
    {
        SceneLock lock(sceneMutex());
        if (g_renderer == nullptr || !g_renderer->getRulerView(v)) return JNI_FALSE;
    }
    env->SetDoubleArrayRegion(out, 0, 5, v);
    return JNI_TRUE;
}

extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setOrthoEnabled(JNIEnv *env, jobject thiz, jboolean enabled) {
    SceneLock lock(sceneMutex());
    SessionRecorder::settings().ortho = enabled ? 1 : 0; REC("ORTHO %d", enabled ? 1 : 0);
    if (g_renderer == nullptr) return;
    g_renderer->setOrthoEnabled(enabled);
}
// Oturum kaydının yolu (Kotlin: uygulamanın harici dosya dizini, adb pull ile alınabilir). Aynı yol ikinci kez gelirse
// (yüzey yeniden yaratıldı) hiçbir şey olmaz: kayıt kesilmez. Kayıt bir sonraki karede başlar.
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setRecordingPath(JNIEnv *env, jobject thiz, jstring path) {
    SceneLock lock(sceneMutex());
    if (path == nullptr) return;
    const char* chars = env->GetStringUTFChars(path, nullptr);
    if (chars == nullptr) return;
    const std::string p(chars);
    env->ReleaseStringUTFChars(path, chars);
    if (SessionRecorder::enabled() && SessionRecorder::path() == p) return;
    SessionRecorder::setPath(p);
    g_recBegun = false;
}

// Ekrandaki parmak sayısı (Kotlin dokunma dinleyicisi, her olayda): oturum kaydı yalnız parmak kalkıkken döndürülür
// (yarım jestle başlayan parça oynatılamaz). Sahneyi değiştirmez, kaydedilmez; atomik — kilit gerekmez.
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_setTouchPointers(JNIEnv *env, jobject thiz, jint count) {
    SessionRecorder::setFingers((int)count);
}

// DXF dışa aktarma (storage/DxfExporter.h): R12 ASCII metni; Kotlin SAF ile dosyaya yazar. Sahneyi değiştirmez.
extern "C"
JNIEXPORT jstring JNICALL
Java_com_ms_simplesketch_NativeLib_exportDxf(JNIEnv *env, jobject thiz) {
    SceneLock lock(sceneMutex());
    return env->NewStringUTF(DxfExporter::toDxf(getShapeBox()).c_str());
}

// Hata Bildir (Kotlin BugReport.kt): oturum kaydına "MARK <açıklama>" satırı yazar — oynatıcı hatanın kaydın NERESİNDE
// bildirildiğini gösterir (SS_REPLAY_STOP_AT_MARK). Sahneyi değiştirmez. Metin UTF-16'dan gerçek UTF-8'e çevrilir
// (GetStringUTFChars "değiştirilmiş UTF-8" verir: emoji gibi vekil çiftleri bozuk 6 bayt olurdu).
extern "C"
JNIEXPORT void JNICALL
Java_com_ms_simplesketch_NativeLib_markRecording(JNIEnv *env, jobject thiz, jstring note) {
    SceneLock lock(sceneMutex());
    std::string utf8;
    if (note != nullptr) {
        const jsize n = env->GetStringLength(note);
        const jchar* c = env->GetStringChars(note, nullptr);
        if (c != nullptr) {
            for (jsize i = 0; i < n; ++i) {
                uint32_t cp = c[i];
                if (cp >= 0xD800 && cp <= 0xDBFF && i + 1 < n && c[i + 1] >= 0xDC00 && c[i + 1] <= 0xDFFF)
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (c[++i] - 0xDC00);
                else if (cp >= 0xD800 && cp <= 0xDFFF) cp = 0xFFFD;   // eşsiz vekil
                if (cp < 0x80) utf8 += (char)cp;
                else if (cp < 0x800) { utf8 += (char)(0xC0 | (cp >> 6)); utf8 += (char)(0x80 | (cp & 0x3F)); }
                else if (cp < 0x10000) { utf8 += (char)(0xE0 | (cp >> 12)); utf8 += (char)(0x80 | ((cp >> 6) & 0x3F)); utf8 += (char)(0x80 | (cp & 0x3F)); }
                else { utf8 += (char)(0xF0 | (cp >> 18)); utf8 += (char)(0x80 | ((cp >> 12) & 0x3F)); utf8 += (char)(0x80 | ((cp >> 6) & 0x3F)); utf8 += (char)(0x80 | (cp & 0x3F)); }
            }
            env->ReleaseStringChars(note, c);
        }
    }
    SessionRecorder::mark(utf8);
}
