package com.ms.simplesketch

import android.content.Intent
import android.graphics.PointF
import android.net.Uri
import android.opengl.GLSurfaceView
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.text.method.DigitsKeyListener
import android.view.KeyEvent
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.View
import android.view.ViewConfiguration
import android.view.WindowManager
import android.view.inputmethod.EditorInfo
import android.widget.EditText
import android.widget.ImageButton
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.coordinatorlayout.widget.CoordinatorLayout
import androidx.core.content.ContextCompat
import com.google.android.material.bottomappbar.BottomAppBar
import com.google.android.material.dialog.MaterialAlertDialogBuilder
import java.util.Locale


class MainActivity : AppCompatActivity() {

    private companion object {
        // ISKALANAN dokunuş moddan ÇIKARMAYAN modlar. Bunlarda arka arkaya işlem yapmak
        // olağandır: 2=Çizim, 3=Seç, 17=Kırp, 18=Kısıtlama Sil, 19=Uzat, 21=Yuvarlat,
        // 22=Pah, 23=Öteleme, 24=Aynala, 25=Dizi, 26=Döndür, 27=Ölçekle, 32=Simetri.
        // (Dizi/Döndür/Ölçekle'de İKİNCİ dokunuş kasıtlı olarak boş alana yapılabiliyor;
        // Simetri ÜÇ adımlı, eksene uzanırken bir ıskalama iki seçimi birden çöpe atardı.)
        // Ölçü modları (Uzunluk/Yarıçap/Açı/Mesafe) bilinçli olarak TEK KULLANIMLIK.
        val STICKY_MODES = setOf(2, 3, 17, 18, 19, 21, 22, 23, 24, 25, 26, 27, 32)
        // Çokgen kenar sayısı üst sınırı — native PolygonDrawTool::kMaxSides ile aynı.
        const val MAX_POLYGON_SIDES = 64
        // Periyodik otomatik kayıt aralığı (kullanıcı isteği: 60 sn).
        const val AUTOSAVE_INTERVAL_MS = 60_000L
        // Mod/ikon geri bildirimi için toast süresi (ms). Toast'un kendi en kısa
        // süresi ≈ 2 sn olduğundan bu süre dolunca cancel() ile erken kapatılıyor.
        const val QUICK_TOAST_MS = 800L
        // İki parmak DOKUNUŞU en fazla bu kadar sürebilir; daha uzunu artık
        // yakınlaştırma jesti sayılır. (Sistemin tek-parmak tap eşiği 180 ms,
        // iki parmağın yere inmesi için biraz daha cömert davranılıyor.)
        const val TWO_FINGER_TAP_MS = 300L

        private const val SCENE_EMPTY = 1 shl 14               // NativeLib.getEditState
        private const val PREFS = "SimpleSketchPrefs"          // ProjectStore ile aynı dosya
        private const val LIST_REFRESH_MS = 300L
        private const val KEY_HINTS = "tool_hints_enabled"
        const val STATE_PROJECT_URI = "current_project_uri"
        const val STATE_DRAFT_WRITABLE = "draft_writable"

        // Native sahne (g_shapeBox) SÜREÇ boyunca yaşar, Activity'den bağımsız.
        // Activity yeniden yaratıldığında (karanlık mod, dil değişikliği…) bu true ise
        // sahne hâlâ bellekte demektir ve yeniden YÜKLENMEMELİ; false ise süreç
        // öldürülmüş ve yeniden başlatılmıştır, sahne diskten geri getirilir.
        var sceneInMemory = false

        private val AXIS_LINE = Regex("^[XY]: .*$", RegexOption.MULTILINE)
        private val COORDINATE_PAIR = Regex("\\((-?[\\d.]+), (-?[\\d.]+)\\)")
    }

    private lateinit var glSurfaceView: GLSurfaceView
    private val nativeLib = NativeLib()
    private lateinit var scaleDetector: ScaleGestureDetector
    private lateinit var shapeSelector: ToolStrip
    private lateinit var constraintSelector: ToolStrip
    private lateinit var dimensionSelector: ToolStrip
    private lateinit var viewCard: LinearLayout
    private lateinit var viewButton: ImageButton
    private val toolPanels get() = listOf(shapeSelector, editSelector, constraintSelector, dimensionSelector)
    private lateinit var editSelector: ToolStrip
    private lateinit var propertiesPanel: TextView
    // Araç ipucu satırı (üstte): seçili araç ne bekliyor — bkz. updateToolHint
    private lateinit var topOverlay: View
    private lateinit var toolHintBar: View
    private lateinit var toolHintText: TextView
    private var activeShapeButton: ImageButton? = null
    private val shapeButtons by lazy {
        listOf(R.id.btnPoint, R.id.btnLine, R.id.btnArc, R.id.btnRing, R.id.btnRect, R.id.btnPolyline, R.id.btnPolygon, R.id.btnEllipse)
            .map { findViewById<ImageButton>(it) }
    }
    @Volatile private var constructionMode = false
    private lateinit var constructionRow: View
    private lateinit var rulerRow: View
    private lateinit var gridRow: View
    private lateinit var snapRow: View
    private lateinit var orthoRow: View
    private lateinit var rulerView: RulerView
    private lateinit var selectionButtons: SelectionButtons
    private lateinit var drawnSizeBar: DrawnSizeBar
    // Kısıtlama Listesi paneli (alttan açılan liste) — bkz. setupConstraintListPanel
    private lateinit var constraintListPanel: LinearLayout
    private lateinit var constraintListRows: LinearLayout
    private lateinit var constraintListEmpty: TextView
    // @Volatile: arayüz durumu GL thread'inden de okunuyor (bkz. pushUiStateToNative)
    @Volatile private var currentMode = 3  // Varsayılan: SELECT
    // Şeritlerdeki (kısıtlama/ölçü/düzenleme) mor vurgulu ARAÇ düğmesi ve ait olduğu mod.
    // Mod başka bir şeye geçince yalnız bu düğme beyaza döner (bkz. syncToolHighlight);
    // Snap/Izgara/Ortho/Yardımcı toggle'larına dokunulmaz.
    private var activeToolButton: ImageButton? = null
    private var activeToolMode = -1
    // ── İki parmak DOKUNUŞU ile moddan çıkma ────────────────────────────────
    // Pinch-zoom moddan bağımsız HER ZAMAN aktif olduğu için "ikinci parmak indi"
    // tek başına yeterli bir sinyal DEĞİL — yakınlaştırırken moddan çıkılmamalı.
    // Bu yüzden dokunuş ile yakınlaştırma ayrıştırılıyor: iki parmak kısa sürede,
    // kayda değer bir hareket olmadan kalkarsa DOKUNUŞ sayılır.
    private var twoFingerTapPossible = false
    private var twoFingerDownTime = 0L
    private val twoFingerStart = FloatArray(4)  // x0, y0, x1, y1
    private val touchSlop by lazy { ViewConfiguration.get(this).scaledTouchSlop.toFloat() }

    private var activeToast: Toast? = null
    private val toastHandler = Handler(Looper.getMainLooper())

    // Periyodik otomatik kayıt (kullanıcı isteği 2026-11-03). Eskiden yalnızca onPause'da
    // yazılıyordu: uygulama ön plandayken çöker ya da öldürülürse son çalışma kayboluyordu
    // (emülatörde görüldü). Yalnızca ön plandayken çalışır (onResume → onPause); arka
    // planda onPause zaten yazmış olur. Değişiklik yoksa hiçbir şey yazılmaz.
    private val autoSaveHandler = Handler(Looper.getMainLooper())
    private val periodicAutoSave = object : Runnable {
        override fun run() {
            pm.autoSave(quiet = true)
            autoSaveHandler.postDelayed(this, AUTOSAVE_INTERVAL_MS)
        }
    }
    private val dismissToast = Runnable { activeToast?.cancel() }
    // Yardımcı (construction) geometri görünürlüğü — varsayılan AÇIK. Gizliyken
    // yardımcı şekiller çizilmez, SEÇİLEMEZ ve snap hedefi olmaz; kısıtlamalar
    // yürürlükte kalır (bkz. Shape::showConstruction).
    @Volatile private var showConstruction = true
    @Volatile private var snapEnabled = false
    @Volatile private var gridEnabled = false
    @Volatile private var orthoEnabled = false
    private var fingerMode = true
    /** Son dokunan uç kalem (S Pen) ya da fare: ipucu ve alıştırma parmak modunda bile kalemle çizimi anlatır. */
    private var penInUse = false
    /** Ekrandaki görünüm; açılıştaki değeri Ayarlar'dan ([ViewSettings.constraintView]). */
    @Volatile private var constraintView = ConstraintView.AUTO
    private var constraintViewSetting: ConstraintView? = null
    private lateinit var constraintViewRow: LinearLayout
    // Çokgen aracının hatırladığı kenar sayısı — btnPolygon'a her dokunuşta önce
    // bu değerle önceden doldurulmuş bir dialog açılır (bkz. setupShapeButtons).
    @Volatile private var polygonSides = 3
    // Seçili çizim aracı (DrawShape). Varsayılan Nokta: arayüz açılışta Nokta
    // düğmesini seçili gösteriyor — eskiden native taraf ise Çizgi ile başlıyordu.
    @Volatile private var drawShape = 0

    // ── Ölçü etiketi: basılı tutup sürükleyerek konumlama + üzerine çift dokunarak
    // değer düzenleme (bkz. setupTouchHandler). Yalnızca SELECT modunda, tek parmakla.
    private var dimensionCandidateIndex = -1  // DOWN anında isabet eden geometricConstraints indeksi
    private var dimensionDownX = 0f
    private var dimensionDownY = 0f
    private var draggingDimension = false
    private var lastDimensionTapIndex = -1
    private var lastDimensionTapTime = 0L
    private val dimensionLongPressRunnable = Runnable {
        if (dimensionCandidateIndex >= 0) {
            nativeLib.beginDimensionDrag(dimensionCandidateIndex)
            draggingDimension = true
        }
    }

    // Araç seçili değilken boş tuvale basılı tutma → Geri Al / İleri Al / Seçileni Sil (bkz. EditPopup)
    private var canvasDownX = 0f
    private var canvasDownY = 0f
    private var editPopup: android.widget.PopupWindow? = null
    private val canvasLongPressRunnable = Runnable {
        nativeLib.cancelActiveGesture()     // parmak kalkana kadar görünüm kaymasın
        emptyTap = false
        editPopup = EditPopup.show(glSurfaceView, canvasDownX, canvasDownY, tutorial?.let { it.editCommands and SelectTutorial.SELECT_COMMAND != 0 } ?: true,
            { nativeLib.getEditState() and (tutorial?.editCommands ?: -1) }) { command, done ->
            if (command == R.string.menu_select) {
                // Boş çizimde artı çıkmaz: bir kullanıcı onu çizim aracı sanıp boşta gezdirdi (2026-12-25).
                if (nativeLib.getEditState() and SCENE_EMPTY != 0) showNothingToSelect(true)
                else startSelectAim(true)
                return@show
            }
            glSurfaceView.queueEvent {
                when (command) {
                    R.string.menu_undo -> nativeLib.undoProject()
                    R.string.menu_redo -> nativeLib.redoProject()
                }
                glSurfaceView.requestRender()
                runOnUiThread { checkSelectedShapeInfo(); done() }
            }
        }
    }

    private val pm by lazy { ProjectManager(this, nativeLib) }

    // SAF: dosya oluştur (Kaydet / Farklı Kaydet)
    private val saveFileLauncher = registerForActivityResult(
        ActivityResultContracts.CreateDocument("application/json")
    ) { uri ->
        uri?.let {
            contentResolver.takePersistableUriPermission(
                it, Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_GRANT_WRITE_URI_PERMISSION
            )
            // Adsız çizim (taslak) bir dosyaya dönüşüyorsa taslak yuvası boşalır;
            // yoksa açılış ekranındaki kart artık kayıtlı olan çizimi göstermeye devam ederdi.
            val wasDraft = pm.currentProjectUri == null && pm.draftWritable
            if (pm.saveToUri(it)) {
                if (wasDraft) ProjectStore.deleteDraft(this)
                pm.currentProjectUri = it
                pm.addTrackedUri(it)
                showToast(getString(R.string.toast_saved))
            }
        }
    }

    // SAF: DXF dışa aktar (CAD/CAM için; proje dosyası değildir, geri açılmaz)
    private val exportDxfLauncher = registerForActivityResult(
        ActivityResultContracts.CreateDocument("application/dxf")
    ) { uri ->
        uri?.let {
            val ok = try {
                contentResolver.openOutputStream(it, "wt")?.use { out ->
                    out.write(nativeLib.exportDxf().toByteArray(Charsets.US_ASCII))
                } != null
            } catch (e: Exception) { false }
            showToast(getString(if (ok) R.string.toast_dxf_exported else R.string.toast_dxf_failed), quick = !ok)
        }
    }

    // SAF: dosya aç
    private val openFileLauncher = registerForActivityResult(
        ActivityResultContracts.OpenDocument()
    ) { uri ->
        uri?.let {
            // Önce doğrula: geçersiz dosya (yanlış seçilmiş fotoğraf, bozuk JSON)
            // mevcut proje yapılırsa otomatik kayıt onun ÜZERİNE yazardı.
            if (!pm.loadFromUri(it)) {        // sadece veriyi depolar, GL çağrısı yok
                showToast(getString(R.string.toast_not_a_project_file), quick = false)
                return@let
            }
            contentResolver.takePersistableUriPermission(
                it, Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_GRANT_WRITE_URI_PERMISSION
            )
            pm.currentProjectUri = it
            pm.addTrackedUri(it)
            glSurfaceView.requestRender()     // bir sonraki frame'de yüklenecek
            showToast(getString(R.string.toast_opened))
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        // Çekirdek metinleri (uyarılar, Özellikler, kısıt listesi) arayüzle aynı dilde olsun.
        AppLanguage.syncNative(this, nativeLib)
        setContentView(R.layout.activity_main)

        setupGLSurface()
        setupBottomBarLayout()
        setupModeButtons()
        setupShapeButtons()
        setupConstraintButtons()
        setupDimensionButtons()
        setupViewCard()
        setupEditButtons()
        setupMenuButton()
        setupConstraintListPanel()
        setupBackHandling()
        setupTouchHandler()
        // Uzun basınca ikonun ne işe yaradığı (bkz. IconHelp). Panel ikonları yukarıda
        // kodla eklendiği için en sonda.
        for (root in toolPanels + findViewById<View>(R.id.bottomAppBar) + viewButton + viewCard) {
            IconHelp.attachAll(root)
        }

        if (intent.getBooleanExtra(ProjectStore.EXTRA_TUTORIAL, false)) {
            // Rehber her (yeniden) kuruluşta boş sayfadan başlar ve hiçbir yere kaydetmez.
            pm.draftWritable = false
            val practice = Practice.byName(intent.getStringExtra(ProjectStore.EXTRA_TUTORIAL_LESSON))
            val scene = when (practice) { is Lesson -> practice.scene; Guide.SELECT -> SelectTutorial.SCENE; else -> null }
            glSurfaceView.queueEvent {
                nativeLib.clearProject()
                scene?.let(nativeLib::loadPracticeScene)
                practiceReady = true
                glSurfaceView.requestRender()
            }
            sceneInMemory = true
            selectionButtons.moveAllowed = false; selectionButtons.deleteAllowed = false
            topOverlay.visibility = View.GONE      // ipucu satırının yerini rehber kartı alır
            if (practice == Guide.TOOLS) { showRuler(true); rulerRow.isSelected = true }     // alıştırma kapatıp açtırır; ayar değişmez
            else if (practice != Guide.SELECT) viewButton.visibility = View.GONE
            tutorial = when (practice) {
                is Lesson -> LessonTutorial(tutorialHost, practice)
                Guide.TOOLS -> ToolsTutorial(tutorialHost)
                Guide.SELECT -> SelectTutorial(tutorialHost)
                Guide.FIRST -> FirstDrawingTutorial(tutorialHost)
            }.also { it.start() }
            return
        }
        pm.currentProjectUri = savedInstanceState?.getString(STATE_PROJECT_URI)?.let(Uri::parse)
        pm.draftWritable = savedInstanceState?.getBoolean(STATE_DRAFT_WRITABLE, true) ?: true
        when {
            // İlk açılış: intent'teki proje (ya da boş tuval).
            savedInstanceState == null -> loadFromIntent()
            // Yeniden yaratıldı, süreç aynı: sahne zaten bellekte, DOKUNMA. Eskiden
            // burada da loadFromIntent çalışıyordu — kaydedilmemiş yeni çizim
            // siliniyor, "Farklı Kaydet"/"Temizle" sonrası İLK dosya geri geliyordu.
            sceneInMemory -> Unit
            // Süreç öldürülüp geri getirildi: onPause'un yazdığı son hali yükle.
            else -> restoreAfterProcessDeath()
        }
        sceneInMemory = true
    }

    // ── "Deneyerek öğren" (Tutorial) ──
    private var tutorial: Tutorial? = null
    @Volatile private var practiceReady = false
    private val tutorialHost = object : Tutorial.Host {
        override val context get() = this@MainActivity
        override val root: CoordinatorLayout get() = glSurfaceView.parent as CoordinatorLayout
        override val nativeLib get() = this@MainActivity.nativeLib
        override val mode get() = currentMode
        override val drawShape get() = this@MainActivity.drawShape
        override val shapePanelOpen get() = shapeSelector.visibility == View.VISIBLE
        override val dimensionPanelOpen get() = dimensionSelector.visibility == View.VISIBLE
        override val btnDraw: View get() = findViewById(R.id.btnDraw)
        override val btnRect: View get() = findViewById(R.id.btnRect)
        override val btnDimension: View get() = findViewById(R.id.btnDimension)
        override val btnDistance: View get() = dimensionSelector.row.getChildAt(0)   // ilk düğme: Mesafe
        override val btnLine: View get() = findViewById(R.id.btnLine)
        private fun strip(group: LessonGroup) = when (group) {
            LessonGroup.DRAWING -> shapeSelector
            LessonGroup.CONSTRAINTS -> constraintSelector
            LessonGroup.DIMENSIONS -> dimensionSelector
            LessonGroup.EDITING -> editSelector
        }
        override fun panelOpen(group: LessonGroup) = strip(group).visibility == View.VISIBLE
        override fun panelButton(group: LessonGroup): View = findViewById(when (group) {
            LessonGroup.DRAWING -> R.id.btnDraw
            LessonGroup.CONSTRAINTS -> R.id.btnIntersection     // kısıt şeridini açan düğme (eski kimlik)
            LessonGroup.DIMENSIONS -> R.id.btnDimension
            LessonGroup.EDITING -> R.id.btnEdit
        })
        override val constructionMode get() = this@MainActivity.constructionMode
        override val sceneReady get() = practiceReady
        override fun shapeButton(shape: Int): View = findViewById(when (shape) {
            0 -> R.id.btnPoint; 1 -> R.id.btnLine; 2 -> R.id.btnArc; 3 -> R.id.btnRing; 4 -> R.id.btnRect
            5 -> R.id.btnPolyline; 6 -> R.id.btnPolygon; 7 -> R.id.btnEllipse; else -> R.id.btnConstruction
        })
        override val btnConstraintList: View get() = findViewById(R.id.btnConstraintList)
        override val constraintListOpen get() = constraintListPanel.visibility == View.VISIBLE
        override fun toolButton(lesson: Lesson): View = strip(lesson.group).row.getChildAt(lesson.button)
        override fun startPractice(practice: Practice) {
            startActivity(Intent(intent).putExtra(ProjectStore.EXTRA_TUTORIAL_LESSON, practice.name))      // dönüş çizimi de taşınır
            finish()
        }
        override val btnView: View get() = viewButton
        override val fingerMode get() = this@MainActivity.fingerMode && !penInUse
        override val rulerRow get() = this@MainActivity.rulerRow
        override val gridRow get() = this@MainActivity.gridRow
        override val snapRow get() = this@MainActivity.snapRow
        override val orthoRow get() = this@MainActivity.orthoRow
        override val viewCardOpen get() = viewCard.visibility == View.VISIBLE
        override val editPopupOpen get() = editPopup?.isShowing == true
        override fun closeViewCard() = showViewCard(false)
        override fun closeEditPopup() { editPopup?.dismiss() }
        override val btnDelete: View get() = findViewById(R.id.btnDeleteSelection)
        override fun allowDelete(on: Boolean) { selectionButtons.deleteAllowed = on }
        override val btnMove: View get() = findViewById(R.id.btnMoveSelection)
        override fun allowMove(on: Boolean) { selectionButtons.moveAllowed = on }
        override val movingSelection get() = selectionButtons.dragging
        override val selectAiming get() = selectAim
        override val penInUse get() = this@MainActivity.penInUse
        override val constraintView get() = this@MainActivity.constraintView
        override fun showConstraintsAs(view: ConstraintView) = this@MainActivity.showConstraintsAs(view)
        override val constraintViewRow: View get() = this@MainActivity.constraintViewRow
        override val allButtons: List<View> by lazy {
            val found = mutableListOf<View>()
            fun collect(v: View) {
                if (v is ImageButton) found.add(v)
                else if (v is android.view.ViewGroup) for (i in 0 until v.childCount) collect(v.getChildAt(i))
            }
            listOf(findViewById<View>(R.id.bottomAppBar), shapeSelector, constraintSelector, dimensionSelector, editSelector, viewButton, btnDelete, btnMove).forEach(::collect)
            for (i in 0 until viewCard.childCount) viewCard.getChildAt(i).takeIf { it.hasOnClickListeners() }?.let(found::add)
            found += drawnSizeBar.fieldViews
            found
        }
        override fun worldToScreen(x: Double, y: Double) = rulerView.worldToScreen(x, y)
        override fun gridCorner(p: PointF) = rulerView.gridCorner(p)
        override fun exitTool() = exitToSelectMode(notify = false)
        override fun allowSizeBar(on: Boolean) { drawnSizeBar.allowed = on }
        override fun sizeField(index: Int) = drawnSizeBar.sizeField(index)
        override fun finishTutorial() = leaveTutorial()
    }

    // Çizim ekranından rehbere geçiş: çizim önce yazılır, bu etkinlik kapanır; rehber bitince aynı
    // çizim açılış ekranından açılır gibi yeniden açılır (native sahne SÜREÇTE TEK, iki etkinlik paylaşamaz).
    private fun leaveForPractice(practice: Intent) {
        val uri = pm.currentProjectUri
        // Yazılamadıysa (hata mesajını saveToUri gösterir) çizimi bırakıp gitme.
        if (uri != null && nativeLib.isSceneDirty() && !pm.saveToUri(uri)) return
        pm.autoSave()
        val back = Intent(this, MainActivity::class.java)
        if (uri != null) back.putExtra("project_uri", uri.toString())
        else if (ProjectStore.draftModified(this) != null) back.putExtra(ProjectStore.EXTRA_RESUME_DRAFT, true)
        startActivity(practice.putExtra(ProjectStore.EXTRA_TUTORIAL_RETURN, back))
        finish()
    }

    private fun leaveTutorial() {
        tutorial?.pause()
        editPopup?.dismiss()
        androidx.core.content.IntentCompat.getParcelableExtra(intent, ProjectStore.EXTRA_TUTORIAL_RETURN, Intent::class.java)
            ?.let { startActivity(it) }
        finish()
    }

    override fun onSaveInstanceState(outState: Bundle) {
        super.onSaveInstanceState(outState)
        pm.currentProjectUri?.let { outState.putString(STATE_PROJECT_URI, it.toString()) }
        outState.putBoolean(STATE_DRAFT_WRITABLE, pm.draftWritable)
    }

    // Döndürme Activity'yi yeniden YARATMAZ (manifest'te configChanges): GL yüzeyi
    // yalnızca boyut değiştirir, geri alma geçmişi ve kamera korunur. Ekran
    // genişliğine bağlı panel ölçüleri burada yeniden hesaplanır.
    override fun onConfigurationChanged(newConfig: android.content.res.Configuration) {
        super.onConfigurationChanged(newConfig)
        applyPanelLayout()
    }

    // Native renderer her yüzey oluşumunda varsayılan ayarlarla yeniden yaratılıyor.
    // GL thread'inde, yeni renderer'a arayüzün o anki durumunu gönderir — aksi halde
    // arayüz bir şey (Nokta aracı, Snap açık, yardımcı geometri gizli…), çizim başka
    // bir şey yapardı.
    private fun pushUiStateToNative() {
        nativeLib.setDrawShape(drawShape)
        nativeLib.setPolygonSides(polygonSides)
        nativeLib.setSnapEnabled(snapEnabled)
        nativeLib.setGridEnabled(gridEnabled)
        nativeLib.setOrthoEnabled(orthoEnabled)
        nativeLib.setShowConstruction(showConstruction)
        nativeLib.setConstructionMode(constructionMode)
        nativeLib.setConstraintView(constraintView.ordinal)
        nativeLib.setModeKeepSelection(currentMode)
    }

    override fun onPause() {
        super.onPause()
        IconHelp.dismiss()
        tutorial?.pause()
        autoSaveHandler.removeCallbacks(periodicAutoSave)
        watchConstraintList(false)
        pm.autoSave()
        glSurfaceView.onPause()
        // Ekrandan çıkılınca bekleyen toast/iptal geride kalmasın
        toastHandler.removeCallbacks(dismissToast)
        activeToast?.cancel()
    }

    override fun onResume() {
        super.onResume()
        applyViewSettings()     // Ayarlar'dan dönülmüş olabilir
        glSurfaceView.onResume()
        tutorial?.resume()
        if (constraintListPanel.visibility == View.VISIBLE) watchConstraintList(true)
        autoSaveHandler.removeCallbacks(periodicAutoSave)
        autoSaveHandler.postDelayed(periodicAutoSave, AUTOSAVE_INTERVAL_MS)
        BugReport.maybePromptAfterCrash(this, nativeLib::saveProject, nativeLib::markRecording)
    }

    // --- Setup ---

    private fun setupGLSurface() {
        glSurfaceView = findViewById(R.id.glSurfaceView)
        glSurfaceView.setEGLContextClientVersion(3)
        glSurfaceView.setPreserveEGLContextOnPause(true)
        rulerView = findViewById(R.id.rulerView)
        selectionButtons = setupSelectionButtons()
        drawnSizeBar = DrawnSizeBar(findViewById(R.id.drawnSizeBar), onPickPoint = {
            nativeLib.beginFirstPoint()
            checkPendingFixedPointRequest()
        }) {
            nativeLib.beginDrawnSize(it)
            checkPendingDimensionRequest()
        }
        val myRenderer = MyGLRenderer(nativeLib, this,
            onRendererCreated = { pushUiStateToNative() },
            onViewDrawn = rulerView::update, onSelectionDrawn = selectionButtons::update, onSizesDrawn = drawnSizeBar::update)
        glSurfaceView.setRenderer(myRenderer)
        // Pil: yalnız bir şey değişince çizilir. İstekler çekirdekten gelir (native-lib.cpp SceneEdit).
        glSurfaceView.renderMode = GLSurfaceView.RENDERMODE_WHEN_DIRTY
        nativeLib.frameRequester = glSurfaceView::requestRender
        scaleDetector = ScaleGestureDetector(this, myRenderer)
    }

    private fun setupBottomBarLayout() {
        shapeSelector = findViewById(R.id.shapeSelector)
        constraintSelector = findViewById(R.id.constraintSelector)
        dimensionSelector = findViewById(R.id.dimensionSelector)
        editSelector = findViewById(R.id.editSelector)
        viewCard = findViewById(R.id.viewCard)
        viewButton = findViewById(R.id.btnView)
        propertiesPanel = findViewById(R.id.propertiesPanel)
        topOverlay = findViewById(R.id.topOverlay)
        toolHintBar = findViewById(R.id.toolHintBar)
        topOverlay.addOnLayoutChangeListener { _, left, top, _, _, _, _, _, _ ->
            rulerView.covers = listOf(toolHintBar, propertiesPanel).filter { it.visibility == View.VISIBLE }.map {
                android.graphics.Rect(it.left, it.top, it.right, it.bottom).apply { offset(left - rulerView.left, top - rulerView.top) }
            }
        }
        toolHintText = findViewById(R.id.tvToolHint)
        findViewById<ImageButton>(R.id.btnToolHintClose).setOnClickListener {
            if (selectAim) { startSelectAim(false); return@setOnClickListener }
            if (nothingToSelect) { showNothingToSelect(false); return@setOnClickListener }
            setHintsEnabled(false)
            showToast(getString(R.string.toast_hints_off), quick = false)
        }
        showRuler(isRulerEnabled())
        constraintListPanel = findViewById(R.id.constraintListPanel)
        constraintListRows  = findViewById(R.id.constraintListRows)
        constraintListEmpty = findViewById(R.id.tvConstraintListEmpty)
        applyPanelLayout()
    }

    // Cetvel seçimi kalıcı (Snap / Izgara'nın aksine): bir çalışma modu değil, görünüm tercihi.
    private fun isRulerEnabled() = ViewSettings.ruler(this)

    private fun applyViewSettings() {
        val background = CanvasBackground.current(this)
        nativeLib.setCanvasBackground(background.color and 0xFFFFFF)
        rulerView.setLightCanvas(background.isLight)
        if (fingerMode != ViewSettings.fingerMode(this)) {
            fingerMode = !fingerMode
            updateToolHint()
        }
        drawnSizeBar.allowed = tutorial == null && ViewSettings.sizeBar(this)      // alıştırmada kartın istediği düğmeden başkası çalışmaz
        if (tutorial != null) {     // alıştırma cetveli ve ızgarayı kendi yönetir; anlattığı kısıtlar hep görünür
            showConstraintsAs(ConstraintView.CUSTOM)
            return
        }
        ViewSettings.constraintView(this).let { if (it != constraintViewSetting) { constraintViewSetting = it; showConstraintsAs(it) } }
        val ruler = ViewSettings.ruler(this)
        showRuler(ruler)
        rulerRow.isSelected = ruler
        gridEnabled = ViewSettings.grid(this)
        nativeLib.setGridEnabled(gridEnabled)
        gridRow.isSelected = gridEnabled
    }

    /** Oto gizle / Hepsini gizle / Hepsini göster: listenin başlığındaki göz ve Görünüm kartındaki satır aynı şeyi gösterir. */
    private fun showConstraintsAs(view: ConstraintView) {
        constraintView = view
        nativeLib.setConstraintView(view.ordinal)
        refreshConstraintViewButtons()
        if (constraintListPanel.visibility == View.VISIBLE) rebuildConstraintList()
    }

    private fun refreshConstraintViewButtons() {
        findViewById<ImageButton>(R.id.btnConstraintListAll).apply {
            setImageResource(constraintView.icon)
            contentDescription = getString(R.string.constraints_state, getString(constraintView.nameRes))
        }
        (constraintViewRow.getChildAt(0) as android.widget.ImageView).setImageResource(constraintView.icon)
        (constraintViewRow.getChildAt(1) as TextView).text = getString(R.string.constraints_state, getString(constraintView.nameRes))
    }

    private fun cycleConstraintView() {
        showConstraintsAs(constraintView.next)
        showToast(getString(constraintView.noteRes))
    }

    private fun showRuler(show: Boolean) {
        rulerView.showScale = show
        // İpucu satırı ve Özellikler paneli cetvelin altından / sağından başlasın.
        val inset = if (show) rulerView.thickness.toInt() else 0
        (topOverlay.layoutParams as CoordinatorLayout.LayoutParams).also {
            it.topMargin = inset
            it.leftMargin = inset
            topOverlay.layoutParams = it
        }
    }

    // ── Araç ipucu satırı (2026-12-16, test kullanıcıları: "açıklama yetersiz") ──
    // Araç seçiliyken ne yapılacağını yazar ve araç bırakılana kadar kalır. Metin,
    // uzun basma baloncuğuyla AYNI kaynak (IconHelp). Dokunuşları geçirir (× hariç).
    // Neden üstte: alttaki satırı çizen el ve toast'lar örterdi.
    private fun hintsEnabled() = getSharedPreferences(PREFS, MODE_PRIVATE).getBoolean(KEY_HINTS, true)

    private fun setHintsEnabled(on: Boolean) {
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(KEY_HINTS, on).apply()
        updateToolHint()
    }

    private fun updateToolHint() {
        val button = if (currentMode == 2) activeShapeButton
                     else activeToolButton?.takeIf { activeToolMode == currentMode }
        val text = if (hintsEnabled()) IconHelp.textFor(this, button?.contentDescription, fingerMode && !penInUse) else null
        when {
            selectAim -> toolHintText.setText(R.string.select_aim_hint)       // ipuçları kapalıyken de: başka işareti yok
            nothingToSelect -> toolHintText.setText(R.string.select_nothing)
            text != null -> toolHintText.text = IconHelp.styled(text)
        }
        toolHintBar.visibility = if (selectAim || nothingToSelect || text != null) View.VISIBLE else View.GONE
    }

    private fun applyPanelLayout() {
        val bottomAppBar = findViewById<BottomAppBar>(R.id.bottomAppBar)
        bottomAppBar.post {
            val barHeight = bottomAppBar.height
            (shapeSelector.layoutParams as CoordinatorLayout.LayoutParams)
                .also { it.bottomMargin = barHeight; shapeSelector.layoutParams = it }
            (constraintSelector.layoutParams as CoordinatorLayout.LayoutParams)
                .also { it.bottomMargin = barHeight; constraintSelector.layoutParams = it }
            (dimensionSelector.layoutParams as CoordinatorLayout.LayoutParams)
                .also { it.bottomMargin = barHeight; dimensionSelector.layoutParams = it }
            (editSelector.layoutParams as CoordinatorLayout.LayoutParams)
                .also { it.bottomMargin = barHeight; editSelector.layoutParams = it }
            (viewButton.layoutParams as CoordinatorLayout.LayoutParams)
                .also { it.bottomMargin = barHeight + it.rightMargin; viewButton.layoutParams = it }
            findViewById<View>(R.id.drawnSizeBar).let { bar ->
                bar.layoutParams = (bar.layoutParams as CoordinatorLayout.LayoutParams)
                    .also { it.bottomMargin = (viewButton.layoutParams as CoordinatorLayout.LayoutParams).bottomMargin }
            }
            (viewCard.layoutParams as CoordinatorLayout.LayoutParams).also {
                it.bottomMargin = barHeight + viewButton.height + it.rightMargin * 5 / 3   // düğmenin 8dp üstü
                viewCard.layoutParams = it
            }
            (constraintListPanel.layoutParams as CoordinatorLayout.LayoutParams).also {
                it.bottomMargin = barHeight
                constraintListPanel.layoutParams = it
            }
            if (constraintListPanel.visibility == View.VISIBLE) setConstraintListHeight(constraintListPanel.height)
        }
    }

    private fun setupModeButtons() {
        // Draw: yalnız shapeSelector panelini aç/kapat. Çizim moduna ŞEKİL seçilince geçilir (kullanıcı kararı
        // 2026-12-17: Nokta kendiliğinden seçili gelmesin). Böylece seçim de korunur: yardımcı düğmesi ona uygulanır.
        findViewById<ImageButton>(R.id.btnDraw).setOnClickListener {
            val isVisible = shapeSelector.visibility == View.VISIBLE
            hidePanels()
            if (!isVisible) shapeSelector.visibility = View.VISIBLE
            if (!isVisible || currentMode == 2) setActiveButton(it as ImageButton) else clearActiveButton()
            showToast(getString(R.string.panel_draw))
        }

        // Intersection (Kısıtlamalar): constraintSelector panelini aç/kapat
        findViewById<ImageButton>(R.id.btnIntersection).setOnClickListener {
            val isVisible = constraintSelector.visibility == View.VISIBLE
            hidePanels()
            if (!isVisible) constraintSelector.visibility = View.VISIBLE
            setActiveButton(it as ImageButton)
            showToast(getString(R.string.panel_constraints))
        }

        // Boyutsal Kısıtlamalar: dimensionSelector panelini aç/kapat
        findViewById<ImageButton>(R.id.btnDimension).setOnClickListener {
            val isVisible = dimensionSelector.visibility == View.VISIBLE
            hidePanels()
            if (!isVisible) dimensionSelector.visibility = View.VISIBLE
            setActiveButton(it as ImageButton)
            showToast(getString(R.string.panel_dimensions))
        }

        // Düzenleme Araçları: editSelector panelini aç/kapat
        findViewById<ImageButton>(R.id.btnEdit).setOnClickListener {
            val isVisible = editSelector.visibility == View.VISIBLE
            hidePanels()
            if (!isVisible) editSelector.visibility = View.VISIBLE
            setActiveButton(it as ImageButton)
            showToast(getString(R.string.panel_edit))
        }
    }

    private fun setupEditButtons() {
        // Kırp (mode 17) — bir şeklin, diğer şekillerle kesiştiği yerler arasında
        // kalan parçasına dokununca o parça silinir. Kesişimi yoksa şeklin tamamı gider.
        // DRAW gibi YAPIŞKAN bir mod: boş alana dokunmak moddan çıkarmaz, arka arkaya
        // birçok kırpma yapılabilir (çıkmak için başka bir mod butonuna basılır).
        addPanelButton(editSelector, R.drawable.ic_trim, getString(R.string.tool_trim)) {
            setMode(17)
            setActiveEditButton(it)
        }
        // Uzat (mode 19) — Kırp'ın tersi: bir şeklin dokunduğun UCA en yakın ucu,
        // o yönde karşılaştığı ilk şekle kadar uzar. O yönde kesişen bir şekil yoksa
        // hiçbir şey olmaz (açıklayıcı bir mesaj gösterilir). Kırp gibi YAPIŞKAN mod.
        addPanelButton(editSelector, R.drawable.ic_extend, getString(R.string.tool_extend)) {
            setMode(19)
            setActiveEditButton(it)
        }
        // Yuvarlat (mode 21) — sırayla iki ÇİZGİYE dokun, sonra yarıçapı gir.
        // Dokunduğun TARAFLAR kalır (dört köşeden hangisinin yuvarlanacağını bu belirler);
        // çizgiler teğet noktalarına kadar kırpılır ya da uzatılır. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_fillet, getString(R.string.tool_fillet)) {
            setMode(21)
            setActiveEditButton(it)
        }
        // Pah (mode 22) — Yuvarlat ile birebir aynı akış (sırayla iki ÇİZGİYE dokun,
        // sonra mesafeyi gir), sadece köşeye yay yerine düz bir kesme çizgisi konur.
        // Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_chamfer, getString(R.string.tool_chamfer)) {
            setMode(22)
            setActiveEditButton(it)
        }
        // Öteleme (mode 23) — TEK bir çizgi/yay/halka gövdesine dokun, sonra mesafeyi
        // gir; dokunulan TARAF (Line'da hangi yön, Arc/Ring'de içeri/dışarı) belirler.
        // Orijinal şekil değişmez, bağımsız paralel bir kopya eklenir. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_offset, getString(R.string.tool_offset)) {
            setMode(23)
            setActiveEditButton(it)
        }
        // Aynala (mode 24) — ÖNCE yansıtılacak şekle dokun, SONRA eksene: ya mevcut
        // bir çizgiye, ya da X/Y eksenine. Değer dialogu yok, ikinci dokunuşta anında
        // uygulanır. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_mirror, getString(R.string.tool_mirror)) {
            setMode(24)
            setActiveEditButton(it)
        }
        // Dizi (mode 25) — ÖNCE şekle dokun, SONRA herhangi bir ikinci dokunuş: bu
        // ikisi arasındaki vektör art arda kopyalar arası ADIM'ı belirler. Ardından
        // adet (toplam örnek sayısı) dialogu. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_array, getString(R.string.tool_array)) {
            setMode(25)
            setActiveEditButton(it)
        }
        // Döndür (mode 26) — ÖNCE şekle dokun, SONRA pivot noktasına (bir grip'e
        // denk gelirse tam o konum kullanılır); ardından açı (derece, saat yönünün
        // tersine) dialogu. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_rotate, getString(R.string.tool_rotate)) {
            setMode(26)
            setActiveEditButton(it)
        }
        // Ölçekle (mode 27) — Döndür ile aynı akış, dialogda açı yerine katsayı
        // istenir. Yapışkan mod.
        addPanelButton(editSelector, R.drawable.ic_scale, getString(R.string.tool_scale)) {
            setMode(27)
            setActiveEditButton(it)
        }
        // Kutu Seç (mode 28) — boş alanda sürükle, içine giren TÜM şekiller seçilir
        // (mevcut seçim değişir). Ardından "Seçileni Sil" (menü) veya seçili
        // şekillerden BİRİNİN gövdesinden tutup sürüklemek TÜMÜNÜ birlikte taşır.
        // Yapışkan DEĞİL — bir kutu seçtikten sonra normalde SELECT'e dönülür
        // (art arda kutu seçmek istiyorsa kullanıcı butona tekrar basar).
        addPanelButton(editSelector, R.drawable.ic_box_select, getString(R.string.tool_box_select)) {
            setMode(28)
            setActiveEditButton(it)
        }
    }

    private fun setupShapeButtons() {
        listOf(
            Triple(R.id.btnPoint, 0, R.string.shape_point),
            Triple(R.id.btnLine,  1, R.string.shape_line),
            Triple(R.id.btnArc,   2, R.string.shape_arc),
            Triple(R.id.btnRing,  3, R.string.shape_circle),
            Triple(R.id.btnRect,  4, R.string.shape_rectangle),
            Triple(R.id.btnPolyline, 5, R.string.shape_polyline),
            Triple(R.id.btnEllipse, 7, R.string.shape_ellipse)
        ).forEach { (btnId, shape, label) ->
            findViewById<ImageButton>(btnId).setOnClickListener {
                if (currentMode != 2) setMode(2)
                drawShape = shape
                nativeLib.setDrawShape(shape)
                setActiveShapeButton(it as ImageButton)
                if (!hintsEnabled()) showToast(getString(label))   // ipucu satırı adı zaten yazıyor
            }
        }
        shapeButtons.forEach { it.setBackgroundResource(R.drawable.bg_shape_button) }
        findViewById<ImageButton>(R.id.btnConstruction).setOnClickListener { onConstructionButton() }

        // Çokgen — diğer şekil butonlarının AKSİNE dokunulunca doğrudan çizim moduna
        // geçmez: ÖNCE kenar sayısı dialogu açılır (kullanıcı isteği — Array/Rotate/
        // Scale'in "önce çiz, sonra değer sor" akışının TERSİ). Onaylanınca hem native
        // tarafa (setPolygonSides) hem de rozet TextView'a (tvPolygonSides) yazılır.
        findViewById<ImageButton>(R.id.btnPolygon).setOnClickListener {
            showPolygonSidesDialog()
        }
    }

    // Çizim şeridinin ilk düğmesi (FreeCAD'deki gibi, kullanıcı kararı 2026-12-17; eski ≡ → "Yardımcı Yap/Kapa"):
    // seçili şekil varsa onu yardımcı ↔ normal çevirir, yoksa çizim modunu değiştirir (şerit mavi = yardımcı).
    private fun onConstructionButton() {
        glSurfaceView.queueEvent {
            val converted = nativeLib.toggleConstructionSelected()
            glSurfaceView.requestRender()
            runOnUiThread {
                if (converted) showToast(getString(R.string.toast_construction_converted))
                else setConstructionMode(!constructionMode)
            }
        }
    }

    private fun setConstructionMode(on: Boolean) {
        constructionMode = on
        nativeLib.setConstructionMode(on)
        // Yardımcı çizgiler gizliyken çizilen şekil anında kaybolurdu: göster.
        if (on && !showConstruction) constructionRow.performClick()
        refreshShapeButtons()
        showToast(getString(if (on) R.string.toast_construction_mode_on else R.string.toast_construction_mode_off))
    }

    private fun showPolygonSidesDialog() {
        // Koyu diyalog stili: görünümler diyaloğun temalı bağlamıyla, renkler paletten (SketchDialogs.kt).
        val builder = SketchDialogs.builder(this)
        val input = SketchDialogs.styleEditText(EditText(builder.context).apply {
            inputType = InputType.TYPE_CLASS_NUMBER
            setText(polygonSides.toString())
            selectAll()
        })
        val pad = (20 * resources.displayMetrics.density).toInt()
        val content = LinearLayout(builder.context).apply {
            orientation = LinearLayout.VERTICAL   // alan diyalog genişliğinde
            setPadding(pad, pad / 2, pad, 0); addView(input)
        }
        builder
            .setTitle(withSuggestedValue(getString(R.string.polygon_sides_title)))
            .setView(content)
            .setPositiveButton(R.string.action_ok) { _, _ ->
                val sides = input.text.toString().toIntOrNull()
                if (sides == null || sides < 3) {
                    showToast(getString(R.string.polygon_min_sides), quick = false)
                    return@setPositiveButton
                }
                if (sides > MAX_POLYGON_SIDES) {
                    showToast(getString(R.string.polygon_max_sides, MAX_POLYGON_SIDES), quick = false)
                    return@setPositiveButton
                }
                polygonSides = sides
                findViewById<TextView>(R.id.tvPolygonSides).text = sides.toString()
                if (currentMode != 2) setMode(2)
                drawShape = 6
                nativeLib.setPolygonSides(sides)
                nativeLib.setDrawShape(6)
                setActiveShapeButton(findViewById(R.id.btnPolygon))
                showToast(getString(R.string.polygon_toast, sides))
            }
            .setNegativeButton(R.string.action_cancel, null)
            .showWithKeyboard(listOf(input))
            .also { requireSuggestedValue(it, input) }
    }

    private fun setupConstraintButtons() {
        // Sıra (kullanıcı kararı 2026-11-13): en sık kullanılan Çakışık başta; kısıtlama
        // araçları. Görünüm/yakalama anahtarları 1.2.0'da Görünüm kartına taşındı.
        // Eş Merkezli düğmesi (mode 30) KALDIRILDI — iki daire merkezini Çakışık ile
        // birleştirmek aynı kısıtı verir; mevcut Eş Merkezli kısıtları listede kalır.
        // Çakışık (mode 20) — birleşik araç (2026-11-13, kullanıcı kararı): ayrı
        // "Çakışık Nokta" düğmesi (mode 6) kaldırıldı, ikon "nokta şekil üzerinde"
        // ikonu. Önce bir NOKTA, sonra hedef: başka bir nokta → çakışık; eksen/orijin →
        // ona çakışık; bir şeklin gövdesi → nokta o şeklin üzerinde (gövde boyunca
        // serbest). Ayrıntı: ModeDispatcher::handlePointOnShapeMode.
        addConstraintButton(R.drawable.ic_point_on_shape, getString(R.string.tool_coincident)) {
            setMode(20)
            setActiveConstraintButton(it)
        }
        // Kesişim: uygulanmış (mode 5)
        addConstraintButton(R.drawable.ic_intersection, getString(R.string.tool_intersection)) {
            setMode(5)
            setActiveConstraintButton(it)
        }
        // Teğet kısıtlama (mode 11)
        addConstraintButton(R.drawable.ic_tangent, getString(R.string.tool_tangent)) {
            setMode(11)
            setActiveConstraintButton(it)
        }
        // Yatay kısıtlama (mode 7)
        addConstraintButton(R.drawable.ic_horizontal, getString(R.string.tool_horizontal)) {
            setMode(7)
            setActiveConstraintButton(it)
        }
        // Dikey kısıtlama (mode 8)
        addConstraintButton(R.drawable.ic_vertical, getString(R.string.tool_vertical)) {
            setMode(8)
            setActiveConstraintButton(it)
        }
        // Paralel kısıtlama (mode 9)
        addConstraintButton(R.drawable.ic_parallel, getString(R.string.tool_parallel)) {
            setMode(9)
            setActiveConstraintButton(it)
        }
        // Eş Uzunluk kısıtlama (mode 10): iki çizgi → boylar; iki daire/yay → yarıçaplar;
        // çizgi + daire/yay kabul edilmez. Ayrı Eş Yarıçap düğmesi (mode 29) KALDIRILDI
        // (kullanıcı kararı 2026-11-12); mevcut Eş Yarıçap kısıtları listede görünmeye devam eder.
        addConstraintButton(R.drawable.ic_equal_length, getString(R.string.tool_equal_length)) {
            setMode(10)
            setActiveConstraintButton(it)
        }
        // Simetri (mode 32) — ÜÇ adım: nokta → nokta → eksen (bir çizgi ya da X/Y).
        // Aynala'dan farkı: kopya üretmez, CANLI bir kısıtlama kurar (biri
        // sürüklenince öteki aynada takip eder).
        addConstraintButton(R.drawable.ic_symmetric, getString(R.string.tool_symmetric)) {
            setMode(32)
            setActiveConstraintButton(it)
        }
        // Sabit Nokta kısıtlama (mode 31) — bir grip'e (uç/merkez) dokun, X/Y dialogu
        // açılır (mevcut konumla önceden dolu), onaylanınca o koordinata kilitlenir
        addConstraintButton(R.drawable.ic_fixed_point, getString(R.string.tool_fixed_point)) {
            setMode(31)
            setActiveConstraintButton(it)
        }
        // Kısıtlama Sil (mode 18) — ekrandaki kısıtlama İKONUNA dokunmak o kısıtlamayı
        // kaldırır (şekli değil). Çakışıklık ikonuna dokunmak o noktadaki çakışıklığın
        // TAMAMINI çözer. Kırp gibi YAPIŞKAN bir mod: boş alana dokunmak moddan çıkarmaz.
        addConstraintButton(R.drawable.ic_delete_constraint, getString(R.string.tool_delete_constraint)) {
            setMode(18)
            setActiveConstraintButton(it)
        }
    }

    // ── Görünüm kartı (1.2.0, kullanıcı kararı 2026-12-16/17) ──
    // Kısıtlama OLMAYAN anahtarlar (eskiden Kısıtlamalar şeridinin kaydırılan sonundaydı, bulunmuyordu) ve
    // Ekrana Sığdır (eskiden ≡ menüsünde). Yüzen düğmenin ÜSTÜNE açılan kart: "her şeyi alta dizmeyelim".
    // Kartı açmak ya da anahtara basmak seçili aracı bırakmaz, açık araç şeridini kapatmaz.
    private fun setupViewCard() {
        viewButton.setOnClickListener { showViewCard(viewCard.visibility != View.VISIBLE) }
        // Araç şeritleri pek çok yerden açılıp kapanıyor; düğme ve kart hepsini tek yerden izler.
        viewButton.viewTreeObserver.addOnGlobalLayoutListener {
            val list = if (constraintListPanel.visibility == View.VISIBLE) constraintListPanel.height else 0
            toolPanels.forEach { it.translationY = -list.toFloat() }     // şerit listenin üstünde durur
            val lift = -(list + (toolPanels.firstOrNull { it.visibility == View.VISIBLE }?.height ?: 0)).toFloat()
            viewButton.translationY = lift
            findViewById<View>(R.id.drawnSizeBar).translationY = lift
            viewCard.translationY = lift
            selectionButtons.relayout()
        }

        addViewRow(R.drawable.ic_zoom_fit, R.string.menu_zoom_fit) {
            showViewCard(false)     // sonuç kartın altında kalmasın
            glSurfaceView.queueEvent {
                nativeLib.zoomToFit()
                glSurfaceView.requestRender()
            }
        }
        // Ayraç: düz View, wrap_content kartı ekran genişliğine iter; FrameLayout içeriği kadar ister.
        viewCard.addView(android.widget.FrameLayout(this).apply { setBackgroundColor(getColor(R.color.sketch_outline)) },
            LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, resources.displayMetrics.density.toInt().coerceAtLeast(1)))
        // Cetvel — kenar cetveli (RulerView); yalnız gösterge, native tarafa bilgi gitmez
        rulerRow = addViewToggle(R.drawable.ic_ruler, R.string.tool_ruler, isRulerEnabled()) { on ->
            if (tutorial == null) ViewSettings.setRuler(this, on)
            showRuler(on)
        }
        // Izgara — hem ekranda ızgara çizimi hem ızgaraya yapışma birlikte açılır/kapanır
        gridRow = addViewToggle(R.drawable.ic_grid, R.string.tool_grid, gridEnabled) { on ->
            if (tutorial == null) ViewSettings.setGrid(this, on)
            gridEnabled = on
            nativeLib.setGridEnabled(on)
        }
        snapRow = addViewToggle(R.drawable.ic_snap, R.string.tool_snap, snapEnabled) { on ->
            snapEnabled = on
            nativeLib.setSnapEnabled(on)
        }
        // Ortho — çizim sırasında ikinci nokta yatay/dikeye (90°) kilitlenir
        orthoRow = addViewToggle(R.drawable.ic_ortho, R.string.tool_ortho, orthoEnabled) { on ->
            orthoEnabled = on
            nativeLib.setOrthoEnabled(on)
        }
        constraintViewRow = addViewRow(constraintView.icon, R.string.settings_constraints) { cycleConstraintView() }
        // Yardımcı geometriyi göster/gizle. queueEvent: setShowConstruction gizlenen şekillerin SEÇİMİNİ de
        // temizliyor, yani box->shapes'e yazıyor; GL thread'inde yapılmalı (toggleConstructionSelected gibi).
        constructionRow = addViewToggle(R.drawable.ic_show_construction, R.string.tool_show_construction, showConstruction) { on ->
            showConstruction = on
            glSurfaceView.queueEvent {
                nativeLib.setShowConstruction(on)
                glSurfaceView.requestRender()
                runOnUiThread { checkSelectedShapeInfo() }      // gizlenen şeklin bilgisi ekranda kalmasın
            }
        }
    }

    private fun showViewCard(show: Boolean) {
        if (show == (viewCard.visibility == View.VISIBLE)) return
        viewButton.setColorFilter(getColor(if (show) R.color.sketch_accent else R.color.sketch_text))
        if (!show) { viewCard.animate().cancel(); viewCard.visibility = View.GONE; return }
        // Kart listenin üstüne sığsın: liste en küçük boyuna iner.
        if (constraintListPanel.visibility == View.VISIBLE) setConstraintListHeight(0)
        viewCard.visibility = View.VISIBLE
        viewCard.alpha = 0f; viewCard.scaleX = 0.9f; viewCard.scaleY = 0.9f
        viewCard.post {     // düğmeden doğru büyür; boyut ilk yerleşimden sonra belli
            viewCard.pivotX = viewCard.width.toFloat(); viewCard.pivotY = viewCard.height.toFloat()
            viewCard.animate().alpha(1f).scaleX(1f).scaleY(1f).setDuration(120L).start()
        }
    }

    private fun addViewRow(iconRes: Int, name: Int, onClick: (LinearLayout) -> Unit): LinearLayout {
        val dp = resources.displayMetrics.density
        val row = LinearLayout(this).apply {
            gravity = android.view.Gravity.CENTER_VERTICAL
            setPadding((16 * dp).toInt(), 0, (20 * dp).toInt(), 0)
            contentDescription = getString(name)
            setBackgroundResource(R.drawable.bg_view_row)
            addView(android.widget.ImageView(context).apply {
                setImageResource(iconRes)
                imageTintList = getColorStateList(R.color.view_row_tint)
                isDuplicateParentStateEnabled = true
            }, LinearLayout.LayoutParams((24 * dp).toInt(), (24 * dp).toInt()))
            addView(TextView(context).apply {
                setText(name)
                textSize = 16f
                setTextColor(getColorStateList(R.color.view_row_tint))
                isDuplicateParentStateEnabled = true
                setPadding((16 * dp).toInt(), 0, 0, 0)
            })
            setOnClickListener { onClick(this) }
        }
        viewCard.addView(row, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, (56 * dp).toInt()))
        return row
    }

    private fun addViewToggle(iconRes: Int, name: Int, initial: Boolean, apply: (Boolean) -> Unit): View =
        addViewRow(iconRes, name) {
            it.isSelected = !it.isSelected
            apply(it.isSelected)
        }.also { it.isSelected = initial }

    private fun addConstraintButton(
        iconRes: Int,
        description: String,
        autoToast: Boolean = true,
        onClick: (ImageButton) -> Unit
    ) = addPanelButton(constraintSelector, iconRes, description, autoToast, onClick)

    private fun addPanelButton(
        panel: ToolStrip,
        iconRes: Int,
        description: String,
        autoToast: Boolean = true,
        onClick: (ImageButton) -> Unit
    ): ImageButton {
        val btn = ImageButton(this).apply {
            // Genişliği ToolStrip verir (en az ToolStrip.MIN_SLOT_DP).
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT)
            setImageResource(iconRes)
            setColorFilter(ContextCompat.getColor(this@MainActivity, android.R.color.white))
            contentDescription = description
            setBackgroundColor(android.graphics.Color.TRANSPARENT)
        }
        btn.setOnClickListener {
            if (autoToast && !hintsEnabled()) showToast(description)   // ipucu satırı adı zaten yazıyor
            onClick(btn)
        }
        panel.row.addView(btn)
        return btn
    }

    private fun setupDimensionButtons() {
        // Uzunluk/Mesafe (mode 12) — çizgi gövdesine dokununca o çizginin uzunluğu,
        // bir grip'e (nokta/uç/merkez) dokununca iki nokta (veya noktadan çizgiye
        // dik) mesafesi sabitlenir
        addPanelButton(dimensionSelector, R.drawable.ic_distance, getString(R.string.tool_distance)) {
            setMode(12)
            setActiveDimensionButton(it)
        }
        // Yarıçap (mode 13) — Arc veya Ring
        addPanelButton(dimensionSelector, R.drawable.ic_radius, getString(R.string.tool_radius)) {
            setMode(13)
            setActiveDimensionButton(it)
        }
        // Yatay Mesafe (mode 14)
        addPanelButton(dimensionSelector, R.drawable.ic_distance_h, getString(R.string.tool_distance_h)) {
            setMode(14)
            setActiveDimensionButton(it)
        }
        // Dikey Mesafe (mode 15)
        addPanelButton(dimensionSelector, R.drawable.ic_distance_v, getString(R.string.tool_distance_v)) {
            setMode(15)
            setActiveDimensionButton(it)
        }
        // Açı (mode 16) — iki çizginin gövdesine dokununca aralarındaki açı, bir
        // çizginin gövdesine sonra bir eksene dokununca o eksene göre açısı, bir
        // Arc'ın gövdesine tek dokunuşta yayın kendi (start->end) açısı sabitlenir
        addPanelButton(dimensionSelector, R.drawable.ic_angle, getString(R.string.tool_angle)) {
            setMode(16)
            setActiveDimensionButton(it)
        }
    }

    private fun setupMenuButton() {
        findViewById<ImageButton>(R.id.btnMenu).setOnClickListener { view ->
            val popup = SketchDialogs.popupMenu(this, view)   // koyu menü, gece/gündüz bağımsız
            // "Projeyi Sil" BURADA DEĞİL (kullanıcı isteği 2026-09-03): silme açılış
            // ekranındaki proje kartından yapılıyor (⋮ → Sil). "Nasıl Kullanılır"
            // 2026-12-16'da geri geldi (çizerken takılan yardıma ulaşamıyordu).
            // Öğeler kimlikle ayırt edilir (başlık dile göre değişir).
            // Geri Al / İleri Al / Seçileni Sil: boş tuvale basılı tutunca (EditPopup, kullanıcı kararı 2026-12-17).
            listOf(R.string.menu_recalculate,
                   R.string.menu_save, R.string.menu_save_as, R.string.menu_export_dxf, R.string.menu_open,
                   R.string.menu_clear, R.string.menu_settings, R.string.menu_help)
                .forEach { popup.menu.add(0, it, 0, it) }

            popup.setOnMenuItemClickListener { item ->
                when (item.itemId) {
                    // Sahnedeki tüm kısıtlamaları yeniden çözer. Sürükleme sırasında
                    // her kare TEK bir çözücü çağrısı koştuğu için büyük/bağlı
                    // eskizlerde küçük artıklar birikebiliyor; bu komut onları tek
                    // seferde temizler (kullanıcı isteği, 2026-09-01).
                    R.string.menu_recalculate -> glSurfaceView.queueEvent {
                        nativeLib.recalculateAll()
                        glSurfaceView.requestRender()
                        runOnUiThread { showToast(getString(R.string.toast_recalculated)) }
                    }
                    R.string.menu_save -> {
                        val uri = pm.currentProjectUri
                        if (uri != null) {
                            if (pm.saveToUri(uri)) showToast(getString(R.string.toast_saved))
                        } else {
                            saveFileLauncher.launch(getString(R.string.default_file_name) + ".json")
                        }
                    }
                    R.string.menu_save_as -> saveFileLauncher.launch(
                        pm.getUriDisplayName(pm.currentProjectUri) ?: (getString(R.string.default_file_name) + ".json")
                    )
                    R.string.menu_export_dxf -> exportDxfLauncher.launch(
                        (pm.getUriDisplayName(pm.currentProjectUri)?.substringBeforeLast('.') ?: getString(R.string.default_file_name)) + ".dxf"
                    )
                    R.string.menu_open      -> openFileLauncher.launch(arrayOf("application/json", "*/*"))
                    R.string.menu_clear -> onClearRequested()
                    R.string.menu_settings -> startActivity(Intent(this, SettingsActivity::class.java))
                    R.string.menu_help -> showHelpMenu(view)
                }
                true
            }
            popup.show()
        }
    }

    /** ☰ → Yardım: ana menü kalabalık olmasın diye ayrı küçük menü (testçi geri bildirimi, 2026-12-17). */
    private fun showHelpMenu(anchor: View) {
        val popup = SketchDialogs.popupMenu(this, anchor)
        listOf(R.string.help_title,
               if (hintsEnabled()) R.string.menu_hide_hints else R.string.menu_show_hints,
               R.string.menu_report_bug)
            .forEach { popup.menu.add(0, it, 0, it) }
        popup.setOnMenuItemClickListener { item ->
            when (item.itemId) {
                R.string.help_title -> SketchDialogs.showHelp(this, ::leaveForPractice)
                R.string.menu_hide_hints -> setHintsEnabled(false)
                R.string.menu_show_hints -> setHintsEnabled(true)
                R.string.menu_report_bug -> BugReport.showReportDialog(this, nativeLib::saveProject, nativeLib::markRecording)
            }
            true
        }
        popup.show()
    }

    // Açık değer dialogu. Pencere görünüp dokunuşları almaya başlayana dek (~100 ms) hızlı ikinci dokunuş hâlâ TUVALE
    // gelir: aynı istek için ikinci dialog açılıyor, "Uygula" üsttekini kapatınca alttaki klavye ve ESKİ değerle
    // kalıyordu (2026-12-16, kullanıcı telefonda bildirdi; kenara çift dokununca emülatörde birebir üretildi).
    private var valueDialog: AlertDialog? = null
    private var swallowGesture = false
    private var gestureShiftX = 0f
    private var gestureShiftY = 0f
    private fun valueDialogOpen() = valueDialog?.isShowing == true

    // Parmak modu (bkz. FingerAim): çizim araçlarında nişan alma, araç yokken uç sürükleme.
    private val fingerAim by lazy {
        FingerAim(resources.displayMetrics.density, touchSlop, nativeLib::aimTouch).also { aim ->
            tutorial?.let { t -> aim.filter = t::aimTarget }
        }
    }

    // Basılı tutma menüsündeki Seç: bir şekil ya da uç artıyla seçilene dek açık. Kalem modunda da parmak nişan alır.
    private var selectAim = false
    private fun startSelectAim(on: Boolean) {
        if (selectAim == on) return
        selectAim = on
        if (on) {           // yeni seçim: eskisi kalırsa ıskalayınca "seçildi" sanılıp Seç kapanırdı
            nativeLib.deselectAll()
            checkSelectedShapeInfo()
        }
        updateToolHint()
    }

    // Boş çizimde Seç: uyarı üst satırda, toast değil (toast tam da anlattığı kalem düğmesini örtüyordu).
    private var nothingToSelect = false
    private val hideNothingToSelect = Runnable { showNothingToSelect(false) }
    private fun showNothingToSelect(on: Boolean) {
        toastHandler.removeCallbacks(hideNothingToSelect)
        nothingToSelect = on
        if (on) toastHandler.postDelayed(hideNothingToSelect, 6000L)
        updateToolHint()
    }

    /** Boş yere kısa dokunuş seçimi bırakır (iniş boş yere geldiyse; kayarsa görünüm kayar, basılı tutulursa menü açılır). */
    private var emptyTap = false

    // TAŞI tutamağı GL kuyruğundan işlenir: çekirdek çağrısı sahne kilidini (çözüm + çizim boyunca tutulur) beklerdi, arayüzde
    // kayan düğme de onunla takılırdı (2026-12-23, kullanıcı Oppo'da "kasıyor" dedi). Bekleyen hareketlerin yalnız sonuncusu işlenir.
    private val handleMove = java.util.concurrent.atomic.AtomicReference<android.graphics.PointF?>()

    private fun dragSelection(action: Int, x: Float, y: Float) {
        if (action != MotionEvent.ACTION_MOVE) glSurfaceView.queueEvent { nativeLib.dragSelection(action, x, y) }
        else if (handleMove.getAndSet(android.graphics.PointF(x, y)) == null)
            glSurfaceView.queueEvent { handleMove.getAndSet(null)?.let { nativeLib.dragSelection(action, it.x, it.y) } }
    }

    private fun setupSelectionButtons(): SelectionButtons {
        val delete = findViewById<ImageButton>(R.id.btnDeleteSelection)
        delete.setOnClickListener {
            glSurfaceView.queueEvent {
                nativeLib.deleteSelected()
                glSurfaceView.requestRender()
                runOnUiThread { checkSelectedShapeInfo() }
            }
        }
        return SelectionButtons(findViewById(R.id.btnMoveSelection), delete, glSurfaceView, ::dragSelection,
            onMoved = { glSurfaceView.queueEvent { runOnUiThread { checkSelectedShapeInfo(); checkConstraintWarning() } } }) {
            val gap = 8 * resources.displayMetrics.density
            val inset = (if (rulerView.showScale) rulerView.thickness else 0f) + gap
            val panel = (toolPanels + constraintListPanel).filter { it.visibility == View.VISIBLE }.minOfOrNull { it.y } ?: Float.MAX_VALUE
            val bottom = minOf(panel, findViewById<View>(R.id.bottomAppBar).y) - glSurfaceView.y - gap
            val area = android.graphics.RectF(inset, inset, glSurfaceView.width - gap, bottom)
            if (area.width() <= 0 || area.height() <= 0) null
            else area to rulerView.covers.map { android.graphics.RectF(it) } +
                android.graphics.RectF(0f, 0f, viewButton.width.toFloat(), viewButton.height.toFloat())
                    .apply { offset(viewButton.x - glSurfaceView.x, viewButton.y - glSurfaceView.y) }
        }
    }

    /** Parmak artıyla mı çalışıyor: çizim, kısıtlama, ölçü ve düzenleme araçları; araç yokken yalnız [selectAim]. Kutu Seç (28) sürüklemeyle çalışır. */
    private fun aimsWith(event: MotionEvent) =
        fingerAim.active || (selectAim && FingerAim.isFinger(event)) || (currentMode != 3 && currentMode != 28 && fingerMode && FingerAim.isFinger(event))

    // Ölçüm/kısıtlama modundayken boş alana dokunulduysa SELECT'e geç. Hariç tutulanlar YAPIŞKAN modlar: 2=Çizim, 3=Seç,
    // 17=Kırp, 18=Kısıtlama Sil, 19=Uzat, 21=Yuvarlat, 22=Pah, 23=Öteleme, 24=Aynala, 25=Dizi, 26=Döndür, 27=Ölçekle —
    // bunlarda arka arkaya işlem yapmak olağan, ıskalanan dokunuş moddan çıkarmamalı (Dizi/Döndür/Ölçekle'de ikinci
    // dokunuş zaten bilerek boş alana yapılabiliyor). 32=Simetri de yapışkan: üç adımlı en uzun akış, eksene uzanırken
    // yapılan bir ıskalama iki bilinçli nokta seçimini birden çöpe atardı.
    private fun exitIfMissed() {
        if (currentMode !in STICKY_MODES && nativeLib.wasLastTouchMiss()) exitToSelectMode(notify = false)
    }

    private fun setupTouchHandler() {
        glSurfaceView.setOnTouchListener { _, event ->
            val action = event.actionMasked
            // Değer dialogu açıkken başlayan jest bütünüyle yutulur (bkz. valueDialog).
            if (action == MotionEvent.ACTION_DOWN) {
                if (penInUse == FingerAim.isFinger(event)) { penInUse = !penInUse; updateToolHint() }
                val aim = tutorial?.takeUnless { valueDialogOpen() }?.touchTarget(PointF(event.x, event.y))
                swallowGesture = valueDialogOpen() || (tutorial != null && aim == null)
                gestureShiftX = if (aim == null) 0f else aim.x - event.x
                gestureShiftY = if (aim == null) 0f else aim.y - event.y
                tutorial?.touching = !swallowGesture
            }
            if (swallowGesture) return@setOnTouchListener true
            if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) tutorial?.touching = false
            event.offsetLocation(gestureShiftX, gestureShiftY)      // alıştırmada parmak hedefe oturtulur; başka yerde 0
            if (action == MotionEvent.ACTION_DOWN) showViewCard(false)     // kart tuvali örtmesin; dokunuş yine çalışır
            // Oturum kaydı döndürmesi parmak ekrandayken yapılmaz (yarım jestle başlayan parça oynatılamaz): iniş
            // native çağrısından ÖNCE, kalkış SONRA bildirilir — arada çizilen kare temkinli "parmak var" görür.
            if (action == MotionEvent.ACTION_DOWN || action == MotionEvent.ACTION_POINTER_DOWN)
                nativeLib.setTouchPointers(event.pointerCount)
            // İki parmakla yakınlaştırma/uzaklaştırma moddan bağımsız her zaman aktif
            scaleDetector.onTouchEvent(event)
            when (action) {
                MotionEvent.ACTION_DOWN -> {
                    // Ölçü etiketine (Uzunluk/Yarıçap/Açı/Mesafe) dokunuldu mu? SELECT
                    // modunda, isabet varsa bu dokunuş normal seçim/taşıma/kaydırmaya HİÇ
                    // girmez — uzun-basma sürüklemeye, kısa dokunuş (x2) değer düzenlemeye
                    // dönüşebilir (bkz. dimensionLongPressRunnable ve ACTION_UP dalı).
                    dimensionCandidateIndex =
                        if (currentMode == 3 && !selectAim) nativeLib.hitTestDimensionAt(event.x, event.y) else -1
                    if (dimensionCandidateIndex >= 0) {
                        dimensionDownX = event.x; dimensionDownY = event.y
                        toastHandler.postDelayed(
                            dimensionLongPressRunnable,
                            ViewConfiguration.getLongPressTimeout().toLong()
                        )
                    } else if (aimsWith(event)) {
                        // Kare başına toplanıp ileriye TAHMİN edilen konumlar yerine gerçek olaylar: artı olması gerekenden kaçmasın.
                        glSurfaceView.requestUnbufferedDispatch(event)
                        fingerAim.down(event.x, event.y)
                    } else {
                        nativeLib.handleTouch(0, event.x, event.y)
                        emptyTap = currentMode == 3 && tutorial == null && nativeLib.isTouchOnEmptyCanvas()
                        canvasDownX = event.x; canvasDownY = event.y
                        if (currentMode == 3 && fingerMode && FingerAim.isFinger(event) && nativeLib.isDraggingGrip())
                            fingerAim.startLift(event.x, event.y) else fingerAim.endLift()
                        if (currentMode == 3 && tutorial?.editCommands != 0 && nativeLib.isTouchOnEmptyCanvas()) {
                            toastHandler.postDelayed(canvasLongPressRunnable, ViewConfiguration.getLongPressTimeout().toLong())
                        }
                        exitIfMissed()
                    }
                }
                MotionEvent.ACTION_POINTER_DOWN -> {
                    // İkinci parmak indi: pinch-zoom başlıyor olabilir — yarım kalmış
                    // tek-parmak çizim/taşıma/kaydırmayı iptal et, yanlışlıkla
                    // dejenere bir şekil eklenmesin ya da bir şekil yanlış yere taşınmasın
                    if (aimsWith(event)) fingerAim.abort()   // konmuş noktalar ve ilk seçim kalır
                    else nativeLib.cancelActiveGesture()
                    if (draggingDimension) nativeLib.endDimensionDrag()
                    toastHandler.removeCallbacks(dimensionLongPressRunnable)
                    toastHandler.removeCallbacks(canvasLongPressRunnable)
                    emptyTap = false
                    dimensionCandidateIndex = -1
                    draggingDimension = false
                    // İki parmak dokunuşu olabilir mi? Üçüncü parmak inerse artık değil.
                    twoFingerTapPossible = event.pointerCount == 2
                    if (twoFingerTapPossible) {
                        twoFingerDownTime = event.eventTime
                        twoFingerStart[0] = event.getX(0); twoFingerStart[1] = event.getY(0)
                        twoFingerStart[2] = event.getX(1); twoFingerStart[3] = event.getY(1)
                    }
                }
                MotionEvent.ACTION_MOVE -> {
                    if (kotlin.math.hypot(event.x - canvasDownX, event.y - canvasDownY) > touchSlop) {
                        toastHandler.removeCallbacks(canvasLongPressRunnable)
                        emptyTap = false
                    }
                    // Parmaklar kaydıysa bu bir dokunuş değil, yakınlaştırma jesti
                    if (twoFingerTapPossible && twoFingersMovedBeyondSlop(event))
                        twoFingerTapPossible = false
                    if (draggingDimension) {
                        if (event.pointerCount == 1) nativeLib.updateDimensionDrag(event.x, event.y)
                    } else if (dimensionCandidateIndex >= 0) {
                        // Uzun-basma henüz tetiklenmedi: parmak fazla kaydıysa aday düşer
                        // (normal sürükleme/kaydırmaya DÖNÜŞMEZ — parmağını kaldırıp tekrar
                        // dokunması yeterli, nadir bir durum için basit tutuldu).
                        val dx = event.x - dimensionDownX; val dy = event.y - dimensionDownY
                        if (dx * dx + dy * dy > touchSlop * touchSlop) {
                            toastHandler.removeCallbacks(dimensionLongPressRunnable)
                            dimensionCandidateIndex = -1
                        }
                    } else if (aimsWith(event)) {
                        fingerAim.move(event.x, event.y)       // yakınlaştırmadan kalan tek parmak nokta koymaz (active = false)
                    } else if (!scaleDetector.isInProgress && event.pointerCount == 1) {
                        nativeLib.handleTouch(2, event.x, event.y - fingerAim.lift(event.x, event.y))
                    }
                }
                MotionEvent.ACTION_POINTER_UP,
                MotionEvent.ACTION_UP,
                MotionEvent.ACTION_CANCEL -> {
                    toastHandler.removeCallbacks(canvasLongPressRunnable)
                    if (draggingDimension) {
                        nativeLib.endDimensionDrag()
                        draggingDimension = false
                        dimensionCandidateIndex = -1
                    } else if (dimensionCandidateIndex >= 0) {
                        toastHandler.removeCallbacks(dimensionLongPressRunnable)
                        val idx = dimensionCandidateIndex
                        dimensionCandidateIndex = -1
                        // Kısa dokunuş (uzun-basma tetiklenmeden bırakıldı): aynı etikete
                        // kısa süre içinde İKİNCİ kez dokunulduysa değer düzenleme dialogu aç.
                        if (action != MotionEvent.ACTION_CANCEL &&
                            idx == lastDimensionTapIndex &&
                            event.eventTime - lastDimensionTapTime <= ViewConfiguration.getDoubleTapTimeout()
                        ) {
                            nativeLib.beginDimensionEdit(idx)
                            checkPendingDimensionRequest()
                            lastDimensionTapIndex = -1
                        } else if (action != MotionEvent.ACTION_CANCEL) {
                            lastDimensionTapIndex = idx
                            lastDimensionTapTime = event.eventTime
                        }
                    } else if (action == MotionEvent.ACTION_CANCEL && (currentMode == 2 || fingerAim.active)) {
                        // Sistem dokunuşu ÇALDI (kenardan geri hareketi, bildirim perdesi,
                        // gelen arama...). Çizim modunda yeni şekil parmak KALKINCA oluştuğu
                        // için iptali "kalktı" saymak, parmağın o an bulunduğu yerde
                        // istenmemiş bir şekil yaratıyordu (2026-11-04, emülatörde kenardan
                        // başlayan bir çoklu çizgi sürüklemesi geri hareketini tetikledi ve
                        // tuvale rastgele uçlu bir çizgi bıraktı). Yarım şekil OLUŞTURULMADAN
                        // atılır; zaten oluşmuş çoklu çizgi segmentleri korunur.
                        // Diğer modlarda (sürükleme vb.) iptal eskisi gibi "kalktı" sayılır:
                        // şekil bulunduğu yerde bırakılır ve geri alma geçmişine yazılır.
                        if (fingerAim.active) fingerAim.abort() else nativeLib.cancelActiveGesture()
                        glSurfaceView.requestRender()
                    } else {
                        if (aimsWith(event)) { fingerAim.up(event.x, event.y); exitIfMissed() }
                        else nativeLib.handleTouch(1, event.x, event.y - fingerAim.lift(event.x, event.y))
                        fingerAim.endLift()
                        if (emptyTap && action == MotionEvent.ACTION_UP) nativeLib.deselectAll()
                        emptyTap = false
                        if (selectAim && nativeLib.getEditState() and 4 != 0) startSelectAim(false)      // seçildi
                        checkConstraintWarning()
                        checkConstraintWarning(400)
                        checkPendingDimensionRequest()
                        checkPendingFixedPointRequest()
                        checkSelectedShapeInfo()
                        // Kutu Seç TEK KULLANIMLIK: bir kutu çizilip bırakılınca (seçim
                        // native tarafta zaten uygulandı) otomatik SELECT'e dönülür —
                        // kullanıcı hemen ardından seçtiği şekli/şekilleri sürükleyebilsin.
                        // exitToSelectMode() KULLANILMAZ: o, nativeLib.setMode() üzerinden
                        // gider ve setMode HER ZAMAN box->clearAllSelections() çağırır — bu,
                        // kutu seçiminin AZ ÖNCE seçtiği şekilleri anında SİLERDİ (2026-08-25,
                        // kullanıcı "hiçbir şey seçilmiyor" diye bildirdi). setModeKeepSelection
                        // ile SADECE bu geçişte seçim korunuyor.
                        if (action != MotionEvent.ACTION_CANCEL && currentMode == 28) {
                            currentMode = 3
                            nativeLib.setModeKeepSelection(3)
                            hidePanels()
                            clearActiveButton()
                            syncToolHighlight()
                            updateToolHint()
                        }
                        // İki parmak kısa sürede ve kaymadan kalktı: DOKUNUŞ — moddan çık.
                        // (İlk parmak kalkarken ACTION_POINTER_UP gelir, burada yakalanır.)
                        if (action != MotionEvent.ACTION_CANCEL && twoFingerTapPossible &&
                            event.eventTime - twoFingerDownTime <= TWO_FINGER_TAP_MS) {
                            // Seçili şekiller: exitToSelectMode() zaten SELECT modundaysa
                            // (en sık durum) hiçbir şey yapmadan döner, seçim temizlenmez —
                            // bu yüzden ayrıca deselectAll() çağrılıyor.
                            nativeLib.deselectAll()
                            startSelectAim(false)
                            glSurfaceView.requestRender()
                            exitToSelectMode()
                        }
                    }
                    twoFingerTapPossible = false
                }
            }
            when (action) {
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> nativeLib.setTouchPointers(0)
                MotionEvent.ACTION_POINTER_UP -> nativeLib.setTouchPointers(event.pointerCount - 1)
            }
            event.offsetLocation(-gestureShiftX, -gestureShiftY)
            true
        }
    }

    // Kısıtlama çözücüsü (Teğet vb.) bir çelişki bildirdiyse Toast ile göster.
    // İşlem GL thread'inde bir sonraki frame'de tamamlandığı için kısa bir gecikmeyle sorulur.
    private fun checkConstraintWarning(delayMs: Long = 60) {
        glSurfaceView.postDelayed({
            val warning = nativeLib.getConstraintWarning()
            if (warning.isNotEmpty()) showToast(warning, quick = false)
        }, delayMs)
    }

    // Değer dialogu "Uygula": bu bir dokunuş olayı DEĞİL, yani parmak-kalktı yolundaki
    // checkConstraintWarning hiç koşmuyordu — reddedilen bir ölçünün uyarısı ancak bir
    // SONRAKİ dokunuşta, bağlamından kopuk çıkıyordu (2026-11-07, L braket). İşlem GL
    // thread'inde bir sonraki karede koşar ve ölçü değişimi birkaç yeniden-hesaplama turu
    // sürebildiği için iki kez sorulur (ilk soru boş dönerse ikincisi yakalar).
    private fun afterValueDialogApplied() {
        glSurfaceView.requestRender()
        checkConstraintWarning(60)
        checkConstraintWarning(400)
        // Seçili şeklin Özellikler paneli de tazelenir: ölçü değişimi seçili şekli DOLAYLI
        // olarak da değiştirebilir (2026-11-15, planet dişli: güneş 20 → 24 olunca seçili
        // planetin paneli eski "Yarıçap: 10.000"da kalıyordu, bir sonraki dokunuşa dek).
        checkSelectedShapeInfo(60)
        checkSelectedShapeInfo(400)
    }

    // Özellikler paneli: TAM OLARAK bir şekil seçiliyken koordinatlarını gösterir
    // (salt-okunur). checkConstraintWarning ile aynı gecikme deseni — seçim durumu
    // dokunuş anında değişmiş olabilir, bir sonraki karede kesinleşir.
    /** Özellikler: X değerleri kırmızı, Y değerleri yeşil — "X: 1", "Y: 2" satırları ve "(1, 2)" çiftleri. */
    private fun colorCoordinates(info: String): CharSequence = android.text.SpannableString(info).apply {
        fun paint(range: IntRange, color: Int) = setSpan(android.text.style.ForegroundColorSpan(getColor(color)),
            range.first, range.last + 1, android.text.Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
        AXIS_LINE.findAll(info).forEach { paint(it.range, if (it.value[0] == 'X') R.color.sketch_axis_x else R.color.sketch_axis_y) }
        COORDINATE_PAIR.findAll(info).forEach {
            paint(it.groups[1]!!.range, R.color.sketch_axis_x)
            paint(it.groups[2]!!.range, R.color.sketch_axis_y)
        }
    }

    private fun checkSelectedShapeInfo(delayMs: Long = 60) {
        glSurfaceView.postDelayed({
            val info = nativeLib.getSelectedShapeInfo()
            if (info.isNotEmpty()) {
                propertiesPanel.text = colorCoordinates(info)
                propertiesPanel.visibility = View.VISIBLE
            } else {
                propertiesPanel.visibility = View.GONE
            }
        }, delayMs)
    }

    // Boyutsal kısıtlama seçimi (Uzunluk/Yarıçap/Mesafe) tamamlandıysa native taraf
    // bir değer bekliyordur — mevcut ölçüyle önceden doldurulmuş bir dialog açılır.
    // checkConstraintWarning ile aynı gecikme deseni (asıl işlem GL thread'inde
    // bir sonraki karede tamamlanıyor).
    // İki kez sorulur: artıyla seçim parmak KALKARKEN yapılır, yavaş bir karede ilk soru erken kalabilir.
    private fun checkPendingDimensionRequest() = longArrayOf(60, 300).forEach { delay ->
        glSurfaceView.postDelayed({
            if (valueDialogOpen() || !nativeLib.hasPendingDimensionRequest()) return@postDelayed
            val defaultValue = nativeLib.getPendingDimensionDefaultValue()
            showDimensionValueDialog(defaultValue)
        }, delay)
    }

    // ÖN-DOLDURMA HANE SAYISI: C++ tarafındaki `kDisplayDecimals` (utils/DisplayFormat.h)
    // ile AYNI olmalı — burası bir gösterim değil, bir GİRİŞ: kullanıcı değeri
    // düzeltmeden "Uygula"ya basarsa kutuda yazan sayı ölçünün YENİ değeri olur.
    // `%.2f` iken 12.345 uzunluğundaki bir çizgiye ölçü verilirken kutu "12.35"
    // gösteriyor ve onay sessizce 5 mikronluk bir kayma yazıyordu (2026-09-03,
    // CNC hassasiyeti isteği).
    // Ondalık giriş: "." ve "," İKİSİ de, cihaz dili ne olursa olsun. TYPE_NUMBER_FLAG_DECIMAL
    // yalnızca dilin KENDİ ondalık işaretini geçiriyor: İngilizce dilli cihazda "," SESSİZCE
    // düşüyor ve "123,456" → 123456 oluyordu (1000 kat büyük ölçü — emülatörde görüldü,
    // 2026-11-03); Türkçe dilli cihazda "." için aynısı olur. Süzgeç elle veriliyor,
    // setRawInputType ise yalnızca klavyeyi sayısal tutuyor (inputType süzgeci sıfırlardı).
    // DEĞİŞTİRİLMEYEN DEĞER TAM KALIR (2026-11-17, kullanıcı kararı): kutu değeri 3 ondalıkla gösterir; kullanıcı kutuya
    // dokunmadan "Uygula"ya basarsa uygulanan değer yuvarlanmış METİN değil, native'den gelen TAM değerdir — geometri
    // kıpırdamaz. Ölçüldü (emülatör): önerilen 28.653 (gerçek 28.65309…) aynen onaylanınca daire merkezi 1e-4 kayıyordu.
    private fun EditText.valueOrExact(shown: String, exact: Double): Double? =
        if (text.toString() == shown) exact else text.toString().replace(',', '.').toDoubleOrNull()

    private fun EditText.acceptDecimalInput(signed: Boolean) {
        keyListener = DigitsKeyListener.getInstance(if (signed) "0123456789.,-" else "0123456789.,")
        var type = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL
        if (signed) type = type or InputType.TYPE_NUMBER_FLAG_SIGNED
        setRawInputType(type)
    }

    // Değer dialoglarını klavyeyle açar (2026-11-10, kullanıcı kararı — 21. teknik resim):
    // dialog ekranın ortasındaki çizimi örtüyor, düzenlenen ölçünün vurgusu görünmüyordu;
    // klavye ancak alana dokununca açılıyor, eski değer elle siliniyor, ✓ hiçbir şey
    // yapmıyordu. Artık ilk alan odaklı ve TÜMÜ seçili (yazılan değer eskisinin yerine
    // geçer), klavye hemen açık — Android dialogu klavyenin üstüne kaydırdığı için çizim
    // dialog ile klavye arasında görünür. ✓: son alanda Uygula, öncekilerde sonraki alan.
    // Dialogu ekranın üstüne taşımak elendi: büyük telefonda tek elle ulaşılmıyor.
    private fun MaterialAlertDialogBuilder.showWithKeyboard(fields: List<EditText>): AlertDialog {
        val dialog = create()
        fields.forEachIndexed { i, f ->
            val last = i == fields.lastIndex
            f.setSelectAllOnFocus(true)
            f.imeOptions = if (last) EditorInfo.IME_ACTION_DONE else EditorInfo.IME_ACTION_NEXT
            f.setOnEditorActionListener { _, actionId, event ->
                val enter = event != null && event.keyCode == KeyEvent.KEYCODE_ENTER &&
                            event.action == KeyEvent.ACTION_DOWN
                if (actionId != EditorInfo.IME_ACTION_DONE && actionId != EditorInfo.IME_ACTION_NEXT && !enter)
                    return@setOnEditorActionListener false
                // Aynı basış hem IME eylemi hem Enter olayı olarak gelirse ikinci kez uygulanmasın.
                if (!dialog.isShowing) return@setOnEditorActionListener true
                val next = fields.drop(i + 1).firstOrNull { it.isEnabled }
                if (next != null) next.requestFocus()
                else dialog.getButton(AlertDialog.BUTTON_POSITIVE)?.takeIf { it.isEnabled }?.performClick()
                true
            }
        }
        dialog.window?.setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_STATE_ALWAYS_VISIBLE)
        dialog.show()
        valueDialog = dialog
        fields.firstOrNull { it.isEnabled }?.let { it.requestFocus(); it.selectAll() }
        return dialog
    }

    // Döndür / dairesel dizi (2026-11-07, kullanıcı kararı — 6 delikli flanş): açı, TOPLAM
    // adet (orijinal dahil) ve "Tam tur". Tam turda adım native tarafta 360/adet olarak
    // double'da hesaplanır — 7 delik için elle yazılan "51.429" her kopyada birikerek
    // kayardı (CNC hassasiyeti). Kopyalar orijinale kısıtlarla bağlanır.
    private fun showRotateDialog(defaultAngle: Double) {
        val density = resources.displayMetrics.density
        val builder = SketchDialogs.builder(this)
        val ctx = builder.context
        val shownAngle = String.format(Locale.ROOT, "%.3f", defaultAngle)
        val angleInput = SketchDialogs.styleEditText(EditText(ctx).apply {
            acceptDecimalInput(signed = false)
            hint = getString(R.string.rotate_angle_hint)
            setText(shownAngle)
            selectAll()
        })
        val countInput = SketchDialogs.styleEditText(EditText(ctx).apply {
            keyListener = DigitsKeyListener.getInstance("0123456789")
            setRawInputType(InputType.TYPE_CLASS_NUMBER)
            hint = getString(R.string.rotate_count_hint)
            setText("2")
        })
        val fullCircle = SketchDialogs.styleCheckBox(android.widget.CheckBox(ctx).apply {
            text = getString(R.string.rotate_full_circle)
            setOnCheckedChangeListener { _, checked -> angleInput.isEnabled = !checked }
        })
        if (tutorial != null) { angleInput.isEnabled = false; fullCircle.isEnabled = false }     // alıştırma: yalnız adet yazılır
        fun label(t: String) = SketchDialogs.label(ctx, t, muted = true)
        val content = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            val pad = (16 * density).toInt()
            setPadding(pad, pad / 2, pad, 0)
            addView(label(getString(R.string.rotate_angle_label)))
            addView(angleInput)
            addView(label(getString(R.string.rotate_count_label)))
            addView(countInput)
            addView(fullCircle)
        }
        builder
            .setTitle(withSuggestedValue(nativeLib.getPendingDimensionTitle().ifEmpty { getString(R.string.tool_rotate) }))
            .setView(content)
            .setPositiveButton(R.string.action_apply) { _, _ ->
                val angle = angleInput.valueOrExact(shownAngle, defaultAngle)
                val count = countInput.text.toString().toIntOrNull()
                val angleOk = fullCircle.isChecked || (angle != null && angle > 0.0)
                if (count != null && count >= 2 && angleOk) {
                    nativeLib.applyRotateValue(angle ?: 0.0, count, fullCircle.isChecked)
                    afterValueDialogApplied()
                } else {
                    nativeLib.cancelDimensionRequest()
                    showToast(getString(if (count == null || count < 2) R.string.rotate_min_count else R.string.invalid_angle),
                              quick = false)
                }
            }
            .setNegativeButton(R.string.action_cancel) { _, _ -> nativeLib.cancelDimensionRequest() }
            .setOnCancelListener { nativeLib.cancelDimensionRequest() }
            .showWithKeyboard(listOf(angleInput, countInput))
            .also { requireSuggestedValue(it, countInput) }
    }

    /** Alıştırmada yalnız istenen sayı uygulanır: 1500 yazılınca şekil ekrandan taşıyor, ders anlamını yitiriyordu
     *  (kullanıcı bildirimi 2026-12-22). Yanlış sayı yazılırken alan bunu söyler. */
    private fun requireSuggestedValue(dialog: AlertDialog, input: EditText) {
        val wanted = tutorial?.suggestedValue ?: return
        val apply = dialog.getButton(AlertDialog.BUTTON_POSITIVE) ?: return
        apply.isEnabled = input.text.toString().toDoubleOrNull() == wanted.toDouble()
        // EditText.error balonu İptal / Uygula'nın üstünü örtüyordu: uyarı alanın altında ayrı satır.
        val warning = TextView(input.context).apply {
            text = getString(R.string.tutorial_only_value, wanted)
            setTextColor(getColor(R.color.sketch_danger))
            visibility = View.INVISIBLE
        }
        (input.parent as LinearLayout).let { it.addView(warning, it.indexOfChild(input) + 1) }
        input.addTextChangedListener(object : android.text.TextWatcher {
            override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) = Unit
            override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) = Unit
            override fun afterTextChanged(s: android.text.Editable?) {
                val typed = s.toString().replace(',', '.')
                apply.isEnabled = typed.toDoubleOrNull() == wanted.toDouble()
                warning.visibility = if (apply.isEnabled || wanted.toString().startsWith(typed)) View.INVISIBLE else View.VISIBLE
            }
        })
    }

    private fun withSuggestedValue(title: String) = tutorial?.suggestedValue?.let { getString(R.string.tutorial_type_value, title, it) } ?: title

    private fun showDimensionValueDialog(defaultValue: Double) {
        if (nativeLib.isPendingRotateRequest()) {
            showRotateDialog(defaultValue)
            return
        }
        val builder = SketchDialogs.builder(this)
        val ctx = builder.context
        val shown = String.format(Locale.ROOT, "%.3f", defaultValue)
        val input = SketchDialogs.styleEditText(EditText(ctx).apply {
            acceptDecimalInput(signed = false)
            setText(shown)
            selectAll()
        })
        // Başlık NEYİN değerinin girildiğini söyler ("Uzunluk", "Yatay mesafe", "Pah
        // mesafesi"…); ilgili şekiller native tarafta dialog açıkken vurgulanır
        // (2026-11-06 — aynı değerli iki ölçü "Değer Gir" başlığıyla ayırt edilemiyordu).
        val title = withSuggestedValue(nativeLib.getPendingDimensionTitle().ifEmpty { getString(R.string.enter_value) })
        // Ölçekle: varsayılan bağlı profili YERİNDE ölçekler (ölçülerle birlikte);
        // işaretlenirse eski davranış — dokunulan şeklin bağımsız kopyası.
        val isScale = nativeLib.isPendingScaleRequest()
        val copyBox = if (isScale) SketchDialogs.styleCheckBox(android.widget.CheckBox(ctx).apply {
            text = getString(R.string.scale_make_copy)
            isEnabled = tutorial == null
        }) else null
        // Alan her durumda iç boşluklu bir kapta (eskiden tek alan kenara yapışıktı); yalnız görünüm.
        val content: View = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            val pad = (20 * resources.displayMetrics.density).toInt()
            setPadding(pad, pad / 2, pad, 0)
            addView(input)
            if (copyBox != null) addView(copyBox)
        }
        builder
            .setTitle(title)
            .setView(content)
            .setPositiveButton(R.string.action_apply) { _, _ ->
                // Türkçe (ve diğer virgül-ondalıklı) klavyelerde TYPE_NUMBER_FLAG_DECIMAL
                // ondalık tuşu "," basıyor ama toDoubleOrNull yalnızca "." kabul ediyor —
                // kullanıcı "10,5" yazınca sessizce geçersiz sayılıyordu.
                val value = input.valueOrExact(shown, defaultValue)
                if (value != null && value > 0.0) {
                    if (copyBox != null) nativeLib.applyScaleValue(value, copyBox.isChecked)
                    else nativeLib.applyDimensionValue(value)
                    afterValueDialogApplied()
                    // TEK KULLANIMLIK modlar (ölçüler) uygulandıktan sonra SELECT'e döner.
                    // Kullanıcı bildirimi (2026-09-01, cihazda): *"bir ölçü verdiğimde ölçü
                    // etiketi eksenlerden birinin üzerine denk geliyorsa ya da başka bir
                    // şeklin üzerine denk geliyorsa o ölçünün üzerine uzun basarak onu
                    // taşıyamıyorum."* Kök neden burasıydı: etiket sürükleme/düzenleme
                    // hit-testi YALNIZCA SELECT modunda koşuyor (aşağıdaki ACTION_DOWN'daki
                    // `if (currentMode == 3)`), ölçü uygulandıktan sonra ise mod DEĞİŞMİYORDU.
                    // Etiket BOŞ alandaysa ilk basış "ıska" sayılıp modu SELECT'e düşürüyor,
                    // ikinci deneme çalışıyordu — bu yüzden hata yalnızca etiket bir EKSENİN
                    // ya da BAŞKA BİR ŞEKLİN üzerindeyken görünüyordu: orada dokunuş bir
                    // şeye İSABET ettiği için ıska sayılmıyor ve moddan hiç çıkılmıyordu.
                    // Yapışkan araçlar (Yuvarlat/Pah/Öteleme/Dizi/Döndür/Ölçekle) AYNI
                    // dialogu kullandığı için kapsam STICKY_MODES ile daraltılıyor —
                    // onların arka arkaya kullanımı bilinçli bir tasarım.
                    if (currentMode !in STICKY_MODES) exitToSelectMode(notify = false)
                } else {
                    nativeLib.cancelDimensionRequest()
                    showToast(getString(R.string.invalid_value), quick = false)
                }
            }
            .setNegativeButton(R.string.action_cancel) { _, _ -> nativeLib.cancelDimensionRequest() }
            .setOnCancelListener { nativeLib.cancelDimensionRequest() }
            .showWithKeyboard(listOf(input))
            .also { requireSuggestedValue(it, input) }
    }

    // Sabit Nokta seçimi tamamlandıysa (bir grip'e dokunuldu) native taraf X/Y
    // bekliyordur — checkPendingDimensionRequest ile AYNI gecikme deseni, ama AYRI
    // bir round-trip (dimensionValueToApply'ın "value > 0f" kısıtı burada geçerli
    // değil — koordinatlar negatif/sıfır olabilir).
    private fun checkPendingFixedPointRequest() = longArrayOf(60, 300).forEach { delay ->
        glSurfaceView.postDelayed({
            if (valueDialogOpen() || !nativeLib.hasPendingFixedPointRequest()) return@postDelayed
            val defaultX = nativeLib.getPendingFixedPointDefaultX()
            val defaultY = nativeLib.getPendingFixedPointDefaultY()
            showFixedPointDialog(defaultX, defaultY)
        }, delay)
    }

    private fun showFixedPointDialog(defaultX: Double, defaultY: Double) {
        val shownX = String.format(Locale.ROOT, "%.3f", defaultX)
        val shownY = String.format(Locale.ROOT, "%.3f", defaultY)
        val builder = SketchDialogs.builder(this)
        val ctx = builder.context
        val inputX = SketchDialogs.styleEditText(EditText(ctx).apply {
            acceptDecimalInput(signed = true)
            hint = "X"
            setText(shownX)
        })
        val inputY = SketchDialogs.styleEditText(EditText(ctx).apply {
            acceptDecimalInput(signed = true)
            hint = "Y"
            setText(shownY)
        })
        // Başlık hangi ucun sabitlendiğini söyler (2026-11-17, kullanıcı kararı): üst üste duran uçlarda akıllı tercih
        // varsayılandan farklı ucu seçebiliyor, kullanıcı neyi sabitlediğini görmeli.
        val which = nativeLib.getPendingFixedPointLabel()
        val layout = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            val pad = (16 * resources.displayMetrics.density).toInt()
            setPadding(pad, pad, pad, pad)
            addView(inputX)
            addView(inputY)
        }
        if (tutorial != null) { inputX.isEnabled = false; inputY.isEnabled = false }     // alıştırma: olduğu yere kilitlenir
        builder
            .setTitle(if (which.isEmpty()) getString(R.string.fixed_point_title) else getString(R.string.fixed_point_title_with, which))
            .setView(layout)
            .setPositiveButton(R.string.action_apply) { _, _ ->
                // Türkçe klavyede ondalık tuşu "," basıyor, toDoubleOrNull yalnızca "."
                // kabul ediyor (bkz. showDimensionValueDialog'daki aynı düzeltme).
                val x = inputX.valueOrExact(shownX, defaultX)
                val y = inputY.valueOrExact(shownY, defaultY)
                if (x != null && y != null) {
                    nativeLib.applyFixedPointValue(x, y)
                    afterValueDialogApplied()
                    // Sabit Nokta da TEK KULLANIMLIK bir mod — ölçü dialogundaki AYNI
                    // gerekçe (bkz. showDimensionValueDialog). Buradaki tuzak daha da
                    // sinsiydi: sabit nokta ikonu ŞEKLİN GRİP'İNİN ÜZERİNDE duruyor,
                    // yani hemen ardından yapılan bir dokunuş HER ZAMAN bir şeye isabet
                    // ediyor ve moddan asla çıkılmıyordu.
                    if (currentMode !in STICKY_MODES) exitToSelectMode(notify = false)
                } else {
                    nativeLib.cancelFixedPointRequest()
                    showToast(getString(R.string.invalid_value), quick = false)
                }
            }
            .setNegativeButton(R.string.action_cancel) { _, _ -> nativeLib.cancelFixedPointRequest() }
            .setOnCancelListener { nativeLib.cancelFixedPointRequest() }
            .showWithKeyboard(listOf(inputX, inputY))
    }

    // --- Proje yükleme ---

    private fun loadFromIntent() {
        val projectUriStr = intent.getStringExtra("project_uri")
            ?: intent.getStringExtra("project_picker_uri")

        if (intent.getBooleanExtra(ProjectStore.EXTRA_RESUME_DRAFT, false)) {
            // Açılış ekranındaki "Kaydedilmemiş çizim" kartı.
            glSurfaceView.queueEvent {
                if (!pm.loadAutosave()) runOnUiThread { leaveAfterFailedOpen() }
                glSurfaceView.requestRender()
            }
        } else if (projectUriStr != null) {
            val uri = Uri.parse(projectUriStr)
            // Yükleme bitene kadar sahne ne taslak ne de bu dosya: arada gelen bir
            // onPause bekleyen taslağın üzerine yazmasın (bkz. ProjectManager.draftWritable).
            pm.draftWritable = false
            // Açılış ekranında depolamadan yeni seçilen dosya: listeye yalnızca
            // doğrulamadan geçerse girer (bkz. ProjectPickerActivity.openFileLauncher).
            val track = intent.getBooleanExtra("track_project", false)
            glSurfaceView.queueEvent {
                if (pm.loadFromUri(uri)) {
                    // Yalnızca geçerli dosya mevcut proje olur (bkz. openFileLauncher).
                    runOnUiThread {
                        pm.currentProjectUri = uri
                        if (track) {
                            try {
                                contentResolver.takePersistableUriPermission(
                                    uri, Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_GRANT_WRITE_URI_PERMISSION
                                )
                            } catch (_: Exception) { }
                            pm.addTrackedUri(uri)
                        }
                    }
                } else {
                    // Önceki oturumdan kalan sahne bu dosyaymış gibi görünmesin.
                    nativeLib.clearProject()
                    runOnUiThread { leaveAfterFailedOpen() }
                }
                glSurfaceView.requestRender()
            }
        } else {
            glSurfaceView.queueEvent {
                nativeLib.clearProject()
                glSurfaceView.requestRender()
            }
        }
    }

    // Açılamayan bir dosyadan sonra BOŞ, adsız bir çizimde kalınmaz: eskiden kalınıyordu
    // ve çıkarken o boş sahne bekleyen taslağın üzerine yazılıyordu. Açılış ekranına
    // dönülür; taslak yuvasına dokunulmaz. (Toast uygulama bağlamıyla: bu Activity'nin
    // onPause'u kendi toast'ını iptal ediyor.)
    private fun leaveAfterFailedOpen() {
        pm.draftWritable = false
        Toast.makeText(applicationContext, R.string.toast_open_failed_invalid, Toast.LENGTH_LONG).show()
        finish()
    }

    // ☰ → Temizle. Adsız çizimdeyken o çizim zaten taslağın kendisidir (eski davranış,
    // Geri Al ile dönülebilir). Kayıtlı bir projedeyken ise temizlemek YENİ bir adsız
    // çizim başlatır ve o çizim bekleyen taslağın yerine geçer — önce sorulur.
    private fun onClearRequested() {
        if (pm.currentProjectUri == null || ProjectStore.draftModified(this) == null) {
            clearToNewDrawing()
            return
        }
        SketchDialogs.builder(this)
            .setTitle(R.string.draft_pending_title)
            .setMessage(R.string.draft_pending_clear_message)
            .setNegativeButton(R.string.action_cancel, null)
            .setNeutralButton(R.string.draft_discard_and_clear) { _, _ ->
                ProjectStore.deleteDraft(this)
                clearToNewDrawing()
            }
            .setPositiveButton(R.string.draft_continue) { _, _ ->
                glSurfaceView.queueEvent {
                    if (pm.loadAutosave()) runOnUiThread {
                        pm.currentProjectUri = null
                        pm.draftWritable = true
                        showToast(getString(R.string.toast_draft_opened))
                    } else runOnUiThread {
                        showToast(getString(R.string.toast_draft_open_failed), quick = false)
                    }
                    glSurfaceView.requestRender()
                }
            }
            .show()
            .also { SketchDialogs.markDanger(it, AlertDialog.BUTTON_NEUTRAL) }   // "sil ve temizle" taslağı yok eder
    }

    private fun clearToNewDrawing() {
        glSurfaceView.queueEvent { nativeLib.clearProject(); glSurfaceView.requestRender() }
        pm.currentProjectUri = null
        pm.draftWritable = true
        showToast(getString(R.string.toast_cleared))
    }

    // Süreç arka planda öldürülüp kullanıcı geri döndüğünde: onPause en son hali
    // ya projenin kendi dosyasına ya da (adsız çizimde) autosave.json'a yazmıştı.
    // autosave.json eskiden YAZILIYOR ama hiç OKUNMUYORDU.
    private fun restoreAfterProcessDeath() {
        val uri = pm.currentProjectUri
        glSurfaceView.queueEvent {
            val ok = if (uri != null) pm.loadFromUri(uri) else pm.loadAutosave()
            if (!ok) {
                nativeLib.clearProject()
                if (uri != null) runOnUiThread { leaveAfterFailedOpen() }
            }
            glSurfaceView.requestRender()
        }
    }

    // --- UI helpers ---

    // Android Toast'a ÖZEL SÜRE verilemez (LENGTH_SHORT ≈ 2 sn, setDuration'a geçilen
    // başka bir değer yok sayılır) — mod değiştirirken bu çok uzun kalıyordu. Kısa
    // geri bildirimlerde toast'u elle iptal ederek süreyi kısaltıyoruz.
    // quick = false: kullanıcının OKUMASI gereken mesajlar (çelişki uyarısı, hata) —
    // onlar tam LENGTH_SHORT süresince kalır.
    private fun showToast(msg: String, quick: Boolean = true) {
        toastHandler.removeCallbacks(dismissToast)
        activeToast?.cancel()   // arka arkaya dokunuşlarda toast kuyruğu birikmesin
        activeToast = Toast.makeText(this, msg, Toast.LENGTH_SHORT).also {
            it.show()
            if (quick) toastHandler.postDelayed(dismissToast, QUICK_TOAST_MS)
        }
    }

    private fun setMode(mode: Int) {
        currentMode = mode
        selectAim = false
        nothingToSelect = false
        nativeLib.setMode(mode)
        syncToolHighlight()
        refreshShapeButtons()
        updateToolHint()
        // setMode native tarafta HER ZAMAN seçimi temizler (setModeKeepSelection'ın
        // AKSİNE, o Kutu Seçimi'nin kendi geçişi için ayrı bir yol kullanıyor) — panel
        // de senkron gizlenir, bir sonraki dokunuşu (checkSelectedShapeInfo) beklemez.
        propertiesPanel.visibility = View.GONE
    }

    // İki parmağın da başlangıç konumundan sapması dokunma eşiğinin altında mı?
    // (Bu kontrol sırasında parmak indeksleri sabit: üçüncü parmak inince ya da
    // biri kalkınca aday zaten iptal ediliyor.)
    private fun twoFingersMovedBeyondSlop(event: MotionEvent): Boolean {
        if (event.pointerCount < 2) return true
        val slopSq = touchSlop * touchSlop
        for (i in 0..1) {
            val dx = event.getX(i) - twoFingerStart[i * 2]
            val dy = event.getY(i) - twoFingerStart[i * 2 + 1]
            if (dx * dx + dy * dy > slopSq) return true
        }
        return false
    }

    // Tüm modlardan çıkış. Hedef her zaman SELECT (3): sürükleme/taşıma/kaydırma
    // uygulamanın TABAN durumu, ondan "çıkılmaz" — bu yüzden zaten SELECT'teysek
    // ve açık panel yoksa hiçbir şey yapılmaz (gereksiz toast çıkmasın).
    private fun exitToSelectMode(notify: Boolean = true) {
        val panelOpen = toolPanels.any { it.visibility == View.VISIBLE }
        if (currentMode == 3 && !panelOpen) return
        setMode(3)
        hidePanels()
        clearActiveButton()
        if (notify) showToast(getString(R.string.toast_select))
    }

    // ── Kısıtlama Listesi paneli ────────────────────────────────────────────
    // FreeCAD'teki kısıtlama listesinin karşılığı (kullanıcı isteği, 2026-09-01).
    // Alt çubuğun ÜSTÜNDE tam genişlikte açılır (2026-12-19, kullanıcı kararı; eskiden sağdan
    // çekmeceydi): çizim üstte tam genişlikte görünür kalır. Alt bardaki 6. buton açıp kapatır,
    // başlığından tutup çekince boyu değişir (en az 2 satır).
    //
    // İNDEKS KIRILGANLIĞI: satır indeksleri native vektörlerdeki SIRAYA ait. Silme ve
    // gizleme sonrası liste HER ZAMAN baştan çekiliyor (rebuildConstraintList) — aksi
    // halde silinen satırdan sonraki indeksler kayar ve yanlış kısıtlama hedeflenir.
    private fun setupConstraintListPanel() {
        findViewById<ImageButton>(R.id.btnConstraintList).setOnClickListener {
            showConstraintList(constraintListPanel.visibility != View.VISIBLE)
        }
        setupConstraintListDrag()
        // Başlıktaki ayrı "Kapat" düğmesi 2026-11-12'de kaldırıldı (kullanıcı isteği):
        // panel zaten alt bardaki liste düğmesi ve geri tuşuyla kapanıyor.
        // Başlıktaki göz: Oto gizle → Hepsini gizle → Hepsini göster (kullanıcı kararı 2026-12-23; Görünüm kartında da var).
        // Satırlardaki tek tek seçimler bu turda silinmez.
        findViewById<ImageButton>(R.id.btnConstraintListAll).setOnClickListener {
            cycleConstraintView()
        }
    }

    private fun showConstraintList(show: Boolean) {
        if (show) {
            showViewCard(false)
            rebuildConstraintList()
            constraintListPanel.visibility = View.VISIBLE
            setConstraintListHeight(constraintListHeight.takeIf { it > 0 } ?: (canvasHeightAboveBar() * 2 / 5))
            watchConstraintList(true)
        } else {
            constraintListPanel.visibility = View.GONE
            watchConstraintList(false)
            nativeLib.setBottomInset(0f)
        }
    }

    // Liste açıkken kısıtlar başka yoldan da değişir (araçla ekleme, Geri Al, silme, dosya açma; çoğu GL thread'inde
    // sonraki karede). Tek tek izlemek yerine düzenli karşılaştırılır; yalnız DEĞİŞİNCE yeniden kurulur.
    private var constraintListRaw = ""
    private val constraintListRefresh = object : Runnable {
        override fun run() {
            if (constraintListPanel.visibility != View.VISIBLE) return
            if (nativeLib.getConstraintList() != constraintListRaw) rebuildConstraintList()
            constraintListPanel.postDelayed(this, LIST_REFRESH_MS)
        }
    }

    private fun watchConstraintList(on: Boolean) {
        constraintListPanel.removeCallbacks(constraintListRefresh)
        if (on) constraintListPanel.postDelayed(constraintListRefresh, LIST_REFRESH_MS)
    }

    private var constraintListHeight = 0     // son seçilen boy (px); ekran açık kaldıkça hatırlanır

    private fun canvasHeightAboveBar() = glSurfaceView.height - findViewById<View>(R.id.bottomAppBar).height

    /** Boyu sınırlar (2 satır … tuvalin %70'i) ve çizimi üstte kalan alana kaydırır. */
    private fun setConstraintListHeight(px: Int) {
        val min = dp(56 + 2 * 48)
        val h = px.coerceIn(min, (canvasHeightAboveBar() * 7 / 10).coerceAtLeast(min))
        constraintListHeight = h
        constraintListPanel.layoutParams = constraintListPanel.layoutParams.also { it.height = h }
        nativeLib.setBottomInset(h.toFloat())
    }

    @android.annotation.SuppressLint("ClickableViewAccessibility")   // sürükleme ek kolaylık; liste onsuz da kullanılır
    private fun setupConstraintListDrag() {
        var downY = 0f
        var downHeight = 0
        findViewById<View>(R.id.constraintListHeader).setOnTouchListener { _, e ->
            when (e.actionMasked) {
                MotionEvent.ACTION_DOWN -> { downY = e.rawY; downHeight = constraintListPanel.height }
                MotionEvent.ACTION_MOVE -> setConstraintListHeight(downHeight + (downY - e.rawY).toInt())
            }
            true
        }
    }

    private data class ConstraintRow(
        val kind: Char, val index: Int, val iconKey: String, val label: String, val hidden: Boolean
    )

    private var constraintRows: List<ConstraintRow> = emptyList()

    private fun parseConstraintRows(raw: String): List<ConstraintRow> =
        raw.lineSequence()
            .filter { it.isNotBlank() }
            .mapNotNull { line ->
                val f = line.split('|')
                if (f.size < 5) return@mapNotNull null
                val idx = f[1].toIntOrNull() ?: return@mapNotNull null
                ConstraintRow(f[0].firstOrNull() ?: 'G', idx, f[2], f[3], f[4] == "1")
            }
            .toList()

    private fun constraintIconRes(key: String): Int = when (key) {
        "horizontal"     -> R.drawable.ic_horizontal
        "vertical"       -> R.drawable.ic_vertical
        "parallel"       -> R.drawable.ic_parallel
        "equal_length"   -> R.drawable.ic_equal_length
        "tangent"        -> R.drawable.ic_tangent
        "equal_radius"   -> R.drawable.ic_equal_radius
        "concentric"     -> R.drawable.ic_concentric
        "point_on_shape" -> R.drawable.ic_point_on_shape
        "fixed_point"    -> R.drawable.ic_fixed_point
        "symmetric"      -> R.drawable.ic_symmetric
        "length"         -> R.drawable.ic_length
        "radius"         -> R.drawable.ic_radius
        "angle"          -> R.drawable.ic_angle
        "distance_h"     -> R.drawable.ic_distance_h
        "distance_v"     -> R.drawable.ic_distance_v
        "distance"       -> R.drawable.ic_distance
        else             -> R.drawable.ic_coincident
    }

    // dp → piksel. Satır içi ölçüler HAM PİKSEL verilmemeli: ilk sürümde öyleydi ve
    // kullanıcı cihazda bildirdi (2026-09-01) — *"gizleme ve silme ikonları birbirine
    // çok bitişik, yanlış dokunma olabilir"*. Yüksek yoğunluklu bir ekranda 42 piksel
    // ≈ 14dp'ye denk geliyor, yani Android'in önerdiği 48dp'lik dokunma hedefinin çok
    // altında ve iki buton neredeyse bitişik kalıyordu.
    private fun dp(v: Int): Int = (v * resources.displayMetrics.density).toInt()

    private fun rebuildConstraintList() {
        constraintListRaw = nativeLib.getConstraintList()
        constraintRows = parseConstraintRows(constraintListRaw)
        constraintListRows.removeAllViews()
        constraintListEmpty.visibility = if (constraintRows.isEmpty()) View.VISIBLE else View.GONE

        val purple = ContextCompat.getColor(this, R.color.purple_500)
        val white  = ContextCompat.getColor(this, android.R.color.white)
        val dim    = 0xFF666666.toInt()

        for (row in constraintRows) {
            val holder = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = android.view.Gravity.CENTER_VERTICAL
                setPadding(dp(12), dp(2), 0, dp(2))
                layoutParams = LinearLayout.LayoutParams(
                    LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
                // Satıra dokunmak: kısıtlamanın referans verdiği ŞEKİLLERİ seçili yapar,
                // kullanıcı hangi kısıtlamaya baktığını çizimde görsün diye.
                setOnClickListener {
                    glSurfaceView.queueEvent {
                        nativeLib.selectShapesOfConstraint(row.kind, row.index)
                        glSurfaceView.requestRender()
                    }
                }
            }
            holder.addView(android.widget.ImageView(this).apply {
                setImageResource(constraintIconRes(row.iconKey))
                setColorFilter(if (row.hidden) dim else white)
                layoutParams = LinearLayout.LayoutParams(dp(20), dp(20))
                    .apply { marginEnd = dp(10) }
            })
            holder.addView(TextView(this).apply {
                text = row.label
                setTextColor(if (row.hidden) dim else white)
                textSize = 12.5f
                // Satır sınırı YOK: 360dp ekranda "Çakışık" satırları 3 satıra da sığmıyor, kesildiği belli olmuyordu.
                layoutParams = LinearLayout.LayoutParams(0,
                    LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
                    .apply { marginEnd = dp(4) }
            })
            holder.addView(ImageButton(this).apply {
                setImageResource(R.drawable.ic_show_constraints)
                setColorFilter(if (row.hidden) dim else purple)
                background = null
                contentDescription = getString(R.string.show_hide)
                setPadding(dp(9), dp(9), dp(9), dp(9))
                layoutParams = LinearLayout.LayoutParams(dp(44), dp(44))
                setOnClickListener {
                    glSurfaceView.queueEvent {
                        nativeLib.setConstraintHidden(row.kind, row.index, !row.hidden)
                        val view = ConstraintView.entries[nativeLib.getConstraintView()]     // hepsi gizli / görünürken tek göz: CUSTOM
                        glSurfaceView.requestRender()
                        runOnUiThread { constraintView = view; refreshConstraintViewButtons(); rebuildConstraintList() }
                    }
                }
            })
            holder.addView(ImageButton(this).apply {
                setImageResource(R.drawable.ic_delete)
                setColorFilter(white)
                background = null
                contentDescription = getString(R.string.action_delete)
                setPadding(dp(9), dp(9), dp(9), dp(9))
                // İki buton ARASINDA belirgin bir boşluk: bunlar YAN YANA duran ama
                // biri geri alınabilir (gizle), öteki yıkıcı (sil) iki eylem —
                // yanlış dokunma pahalı.
                layoutParams = LinearLayout.LayoutParams(dp(44), dp(44))
                    .apply { marginStart = dp(10); marginEnd = dp(6) }
                setOnClickListener {
                    // Silme GERİ ALINAMAZ bir kayıp gibi görünür (kısıt listeden yok olur)
                    // ama native taraf pushState çağırıyor, yani Geri Al ile dönülebilir.
                    glSurfaceView.queueEvent {
                        val ok = nativeLib.removeConstraintAt(row.kind, row.index)
                        glSurfaceView.requestRender()
                        runOnUiThread {
                            rebuildConstraintList()
                            if (!ok) showToast(getString(R.string.toast_constraint_delete_failed))
                        }
                    }
                }
            })
            constraintListRows.addView(holder)
        }
    }

    // Geri tuşu/hareketi önce açık olanı kapatır: kısıtlama çekmecesi, sonra araç şeridi;
    // ikisi de kapalıysa varsayılan davranış (çizimden çıkış). Eskiden geri tuşu, çekmece
    // açıkken bile doğrudan etkinliği kapatıp kullanıcıyı açılış ekranına atıyordu
    // (2026-11-06, emülatörde bulundu).
    private fun setupBackHandling() {
        onBackPressedDispatcher.addCallback(this, object : androidx.activity.OnBackPressedCallback(true) {
            override fun handleOnBackPressed() {
                when {
                    tutorial != null -> leaveTutorial()
                    selectAim -> startSelectAim(false)
                    viewCard.visibility == View.VISIBLE -> showViewCard(false)
                    constraintListPanel.visibility == View.VISIBLE -> showConstraintList(false)
                    toolPanels.any { it.visibility == View.VISIBLE } -> hidePanels()
                    else -> {
                        isEnabled = false
                        onBackPressedDispatcher.onBackPressed()
                        isEnabled = true
                    }
                }
            }
        })
    }

    private fun hidePanels() {
        toolPanels.forEach { it.visibility = View.GONE }
        showViewCard(false)
    }

    private fun clearActiveButton() {
        listOf(R.id.btnDraw, R.id.btnEdit, R.id.btnIntersection, R.id.btnDimension)
            .forEach { findViewById<ImageButton>(it).clearColorFilter() }
    }

    private fun setActiveButton(activeBtn: ImageButton) {
        clearActiveButton()
        activeBtn.setColorFilter(ContextCompat.getColor(this, R.color.purple_500))
    }

    private fun setActiveShapeButton(activeBtn: ImageButton) {
        activeShapeButton = activeBtn
        refreshShapeButtons()
        updateToolHint()
    }

    // Renk = çizim modu (mavi: yardımcı, beyaz: normal); seçili araç ZEMİNLE ayrılır (bg_shape_button), çünkü
    // seçilinin moru mavinin yanında ayırt edilmiyor.
    private fun refreshShapeButtons() {
        val color = getColor(if (constructionMode) R.color.sketch_construction else R.color.white)
        shapeButtons.forEach {
            it.setColorFilter(color)
            it.isSelected = currentMode == 2 && it === activeShapeButton
        }
        findViewById<TextView>(R.id.tvPolygonSides).setTextColor(color)
        findViewById<View>(R.id.btnConstruction).isSelected = constructionMode
    }

    // 2026-11-10 (20. teknik resim): eskiden şeridin BÜTÜN düğmeleri beyaza boyanıyordu —
    // Teğet seçilince açık olan Snap/Yardımcı Göster "kapalı" görünüyordu. Ve moddan
    // SELECT'e düşülünce (ıskalanan dokunuş) Teğet mor kalıyordu: kullanıcı aracın açık
    // olduğunu sanıp dokunuyor, dokunuşlar seçim yapıyordu.
    private fun setActiveToolButton(activeBtn: ImageButton) {
        activeToolButton?.takeIf { it != activeBtn }
            ?.setColorFilter(ContextCompat.getColor(this, android.R.color.white))
        activeBtn.setColorFilter(ContextCompat.getColor(this, R.color.purple_500))
        activeToolButton = activeBtn
        activeToolMode = currentMode
        updateToolHint()
    }

    private fun syncToolHighlight() {
        val btn = activeToolButton ?: return
        if (activeToolMode == currentMode) return
        btn.setColorFilter(ContextCompat.getColor(this, android.R.color.white))
        activeToolButton = null
        activeToolMode = -1
    }

    private fun setActiveConstraintButton(activeBtn: ImageButton) = setActiveToolButton(activeBtn)
    private fun setActiveDimensionButton(activeBtn: ImageButton) = setActiveToolButton(activeBtn)
    private fun setActiveEditButton(activeBtn: ImageButton) = setActiveToolButton(activeBtn)
}
