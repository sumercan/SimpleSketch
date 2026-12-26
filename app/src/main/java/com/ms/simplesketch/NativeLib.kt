package com.ms.simplesketch

import android.content.Context
import android.content.res.AssetManager
import android.opengl.GLSurfaceView
import android.util.Log
import android.view.ScaleGestureDetector
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10


class NativeLib {

    // Used to load the 'native-lib.so dosyasını yükle
    companion object {
        init {
            System.loadLibrary("native-lib")
        }
    }

    /** Yeni kare isteği (GLSurfaceView.requestRender); her thread'den çağrılabilir. Yüzey yokken null. */
    @Volatile var frameRequester: (() -> Unit)? = null

    // Çekirdek çağırır (native-lib.cpp SceneEdit): ekranı değiştirebilen her çağrıdan sonra.
    @androidx.annotation.Keep
    private fun onFrameNeeded() { frameRequester?.invoke() }

    external fun onSurfaceCreated()
    external fun onSurfaceChanged(width: Int, height: Int)
    external fun onDrawFrame()
    external fun  initAssetManager(assetManager: AssetManager)
    external fun handleTouch(action: Int, x: Float, y: Float)
    /** Parmak modu ([FingerAim]): (x, y) artının ekrandaki yeri. */
    external fun aimTouch(phase: Int, x: Float, y: Float)
    /** Araç seçili değilken tutulan şey bir uç / merkez mi (gövde ya da boş yer değil). */
    external fun isDraggingGrip(): Boolean
    external fun cancelActiveGesture()
    external fun deselectAll()
    external fun wasLastTouchMiss(): Boolean

    // Zoom miktarını (scale factor) gönderen fonksiyon
    external fun handleZoom(focalX: Float, focalY: Float,scaleFactor: Float)

    external fun setMode(mode: Int)
    external fun setModeKeepSelection(mode: Int)

    external fun setDrawShape(shape: Int)
    external fun setPolygonSides(sides: Int)

    external fun saveProject(): String
    private external fun loadScene(data: String, practice: Boolean): Boolean
    fun loadProject(data: String) = loadScene(data, false)
    /** Alıştırma sahnesi: ekrana sığdırılmaz, orijin ortada varsayılan ölçekle açılır. */
    fun loadPracticeScene(data: String) = loadScene(data, true)
    external fun clearProject()
    // Sahne, en son diskteki haliyle (açılış ya da son başarılı kayıt) aynı değil mi?
    // Yükleme beklerken false. Bkz. ProjectManager.autoSave.
    external fun isSceneDirty(): Boolean
    // [data] diske başarıyla yazıldı: bundan sonraki isSceneDirty bununla kıyaslar.
    external fun markPersisted(data: String)
    external fun undoProject()
    external fun redoProject()
    external fun deleteSelected()
    // Sahnedeki TÜM kısıtlamaları yeniden çözer ("Yeniden Hesapla" menü komutu).
    external fun recalculateAll()
    // Kamerayı çizimin tamamı ekrana sığacak biçimde konumlandırır (bkz. GLESRenderer::zoomToFit)
    external fun zoomToFit()
    // Tuvalin altını örten panelin yüksekliği (px): çizim üstte kalan alana kayar (bkz. GLESRenderer::setBottomInset)
    external fun setBottomInset(px: Float)

    // ── Kısıtlama Listesi paneli ────────────────────────────────────────────
    // Satır biçimi: kind|index|iconKey|label|hidden  (bkz. ConstraintList.h)
    // kind: 'G' geometrik/boyutsal, 'C' çakışıklık grubu.
    // İNDEKSLER ÇAĞRI ANINA AİTTİR: her silme/gizleme sonrası liste yeniden çekilmeli.
    external fun getConstraintList(): String
    external fun setConstraintHidden(kind: Char, index: Int, hidden: Boolean)
    /** Kısıt ve ölçülerin görünümü: [ConstraintView.native], 3 = yalnız tek tek gizlenenler gizli (göz düğmesi geçirebilir). */
    external fun setConstraintView(mode: Int)
    external fun getConstraintView(): Int
    external fun removeConstraintAt(kind: Char, index: Int): Boolean
    external fun selectShapesOfConstraint(kind: Char, index: Int)
    // SELECT modunda son iniş boş alana mı geldi (basılı tutma menüsü)
    external fun isTouchOnEmptyCanvas(): Boolean
    // 1 = geri alınabilir, 2 = yinelenebilir, 4 = seçili şekil var; 3–10. bitler seçili şekil sayısı, 14. bit çizim boş
    external fun getEditState(): Int
    // Seçili şekil yoksa hiçbir şey yapmaz ve false döner.
    external fun toggleConstructionSelected(): Boolean
    // Yardımcı mod: açıkken çizilen her şekil yardımcı (mavi) olur.
    external fun setConstructionMode(on: Boolean)
    // Yardımcı (construction) geometriyi gizler/gösterir. Gizliyken çizilmez,
    // seçilemez ve snap hedefi olmaz — kısıtlamalar yürürlükte kalır.
    external fun setShowConstruction(show: Boolean)
    external fun setSnapEnabled(enabled: Boolean)
    external fun setSnapTypes(pointSnap: Boolean, angleSnap: Boolean)
    external fun setGridEnabled(enabled: Boolean)
    /** Tuval zemini (0xRRGGBB); yalnız görünüm, bkz. [CanvasBackground]. */
    external fun setCanvasBackground(rgb: Int)
    external fun setOrthoEnabled(enabled: Boolean)
    // Cetvel (RulerView) için o anki görünüm: [piksel/birim, orijin ekran x, orijin ekran y, ızgara aralığı,
    // ilk görünüm mü (1: hiç kaydırılmadı / yakınlaştırılmadı)].
    // Renderer ya da yüzey hazır değilse false. Yalnız okur (oturum kaydına yazılmaz).
    external fun getRulerView(out: DoubleArray): Boolean
    /** Seçili şeklin ekrandaki kutusu, [SelectionButtons] için: [0] bayraklar (GLESRenderer::getSelectionBox), sonra sol, üst, sağ, alt. */
    external fun getSelectionBox(out: DoubleArray): Boolean
    /** Taşı tutamağı: action 0 iniş, 2 kayma, 1 kalkış; parmağın tuvaldeki yeri. */
    external fun dragSelection(action: Int, x: Float, y: Float)
    // Oturum kaydı (native storage/SessionRecorder): sahneyi değiştiren her çağrı bu dosyaya yazılır; masaüstünde
    // tests/solver_test test_replay_file ile aynen oynatılır. Aynı yol ikinci kez verilirse kayıt kesilmez.
    external fun setRecordingPath(path: String)
    // Hata Bildir: oturum kaydına "MARK <açıklama>" satırı (tek satıra kodlanır; sahneyi değiştirmez). Bkz. BugReport.kt.
    external fun markRecording(note: String)
    // Ekrandaki parmak sayısı (her dokunma olayında): kayıt yalnız parmak kalkıkken döndürülür (SessionRecorder).
    external fun setTouchPointers(count: Int)
    // DXF (R12 ASCII) metni: yardımcı geometri ve ölçüler hariç, tam double hassasiyet (storage/DxfExporter).
    external fun exportDxf(): String

    // Özellikler paneli: TAM OLARAK bir şekil seçiliyken koordinatlarını Türkçe, çok
    // satırlı bir metin olarak döndürür (salt-okunur). Boş string = paneli gizle.
    external fun getSelectedShapeInfo(): String

    // Çekirdek metinlerinin dili: "tr" Türkçe, başka her kod İngilizce (Lang.h).
    external fun setLanguage(code: String)

    // Kısıtlama çözücüsü çelişki tespit ettiyse mesajı döndürür (yoksa boş string)
    external fun getConstraintWarning(): String

    // Boyutsal kısıtlama (Uzunluk/Yarıçap/Mesafe) — seç→dialog→değer-gir akışı
    external fun hasPendingDimensionRequest(): Boolean
    external fun getPendingDimensionDefaultValue(): Double
    external fun applyDimensionValue(value: Double)
    // Dialog başlığı (ölçü türü / araç) ve Ölçekle'ye özgü "kopya" seçeneği
    external fun getPendingDimensionTitle(): String
    external fun isPendingScaleRequest(): Boolean
    external fun isPendingRotateRequest(): Boolean
    external fun applyRotateValue(angle: Double, count: Int, fullCircle: Boolean)
    external fun applyScaleValue(value: Double, copy: Boolean)
    external fun cancelDimensionRequest()

    // Sabit Nokta — Uzunluk/Yarıçap'ın TEK-değerli dialog akışından bağımsız,
    // kendi X/Y round-trip'i (negatif/sıfır değerlere de izin verir)
    external fun hasPendingFixedPointRequest(): Boolean
    external fun getPendingFixedPointDefaultX(): Double
    external fun getPendingFixedPointDefaultY(): Double
    external fun getPendingFixedPointLabel(): String
    external fun applyFixedPointValue(x: Double, y: Double)
    external fun cancelFixedPointRequest()

    // Ölçü etiketini basılı tutup sürükleyerek yeniden konumlama + üzerine çift dokunarak
    // değerini yeniden düzenleme (bkz. MainActivity.setupTouchHandler)
    external fun hitTestDimensionAt(x: Float, y: Float): Int
    external fun beginDimensionDrag(gcIndex: Int)
    external fun updateDimensionDrag(x: Float, y: Float)
    external fun endDimensionDrag()
    external fun beginDimensionEdit(gcIndex: Int)
    /** Az önce çizilen şeklin ölçüleri ya da yarım şeklin ilk noktası, [DrawnSizeBar] için (GLESRenderer::getDrawnSizes). */
    external fun getDrawnSizes(out: DoubleArray)
    external fun beginDrawnSize(index: Int)
    external fun beginFirstPoint()
}

// Renderer sınıfımız
// onRendererCreated: native renderer her yüzey oluşumunda SIFIRDAN yaratılıyor (bkz.
// native-lib onSurfaceCreated) ve araç/snap/mod ayarlarını varsayılana döndürüyor.
// Bu geri çağrı GL thread'inde, yeni renderer hazır olur olmaz arayüzün durumunu
// ona yeniden göndermek için.
class MyGLRenderer(
    private val nativeLib: NativeLib,
    val context: Context,
    private val onRendererCreated: () -> Unit = {},
    /** GL thread'inde, her kareden sonra (bkz. NativeLib.getRulerView). */
    private val onViewDrawn: (DoubleArray) -> Unit = {},
    /** GL thread'inde, her kareden sonra; null = seçim yok. */
    private val onSelectionDrawn: (DoubleArray?) -> Unit = {},
    private val onSizesDrawn: (DoubleArray) -> Unit = {}
) : GLSurfaceView.Renderer,
    ScaleGestureDetector.OnScaleGestureListener {
    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        try {
            val assets = context.assets
            if (assets != null) {
                nativeLib.initAssetManager(assets) //önce çağırman önemli!
                // Oturum kaydı: harici dosya dizini (adb pull ile alınabilir; RELEASE'te run-as gerekmez).
                // Önceki oturum çöktüyse kaydı süreç başında BugReport.onProcessStart korumaya aldı (session.prev.ssrec).
                BugReport.recordingFile(context)?.let { nativeLib.setRecordingPath(it.absolutePath) }
                nativeLib.onSurfaceCreated()
                onRendererCreated()
            } else {
                Log.e("GLES", "Assets null geldi!")
            }
        } catch (e: Exception) {
            Log.e("GLES", "JNI Cagrisi hatasi: ${e.message}")
        }
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        nativeLib.onSurfaceChanged(width, height)
    }

    private val rulerState = DoubleArray(5)
    private val selectionState = DoubleArray(5)
    private val sizeState = DoubleArray(DrawnSizeBar.SIZE)

    override fun onDrawFrame(gl: GL10?) {
        nativeLib.onDrawFrame()
        if (nativeLib.getRulerView(rulerState)) onViewDrawn(rulerState)
        onSelectionDrawn(if (nativeLib.getSelectionBox(selectionState)) selectionState else null)
        nativeLib.getDrawnSizes(sizeState)
        onSizesDrawn(sizeState)
    }

    // Ekranı iki parmakla büyütüp küçültmek için
    override fun onScale(detector: ScaleGestureDetector): Boolean {
        nativeLib.handleZoom(detector.focusX, detector.focusY, detector.scaleFactor)
        return true
    }

    override fun onScaleBegin(p0: ScaleGestureDetector): Boolean {
        return true // ÖNEMLİ: Burası false kalırsa onScale hiç çağrılmaz
    }

    override fun onScaleEnd(p0: ScaleGestureDetector) {
        // Boş bırakabilirsin
    }
}