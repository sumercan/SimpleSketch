package com.ms.simplesketch

import android.app.Activity
import android.app.ActivityManager
import android.app.Application
import android.app.ApplicationExitInfo
import android.content.ClipData
import android.content.Context
import android.content.Intent
import android.os.Build
import android.os.Bundle
import android.text.InputType
import android.view.Gravity
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import androidx.core.content.FileProvider
import java.io.File
import java.io.PrintWriter
import java.io.StringWriter
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/** Süreç başlangıcı: hata raporu çökme denetimi, HİÇBİR etkinlikten ve oturum kaydının başlamasından ÖNCE çalışır. */
class SimpleSketchApp : Application() {
    override fun onCreate() {
        super.onCreate()
        BugReport.onProcessStart(this)
    }
}

/**
 * HATA RAPORU (2026-12-01). Sunucu, internet izni, üçüncü taraf SDK YOK: rapor bir zip olarak paylaşım menüsüne verilir,
 * kullanıcı nereye göndereceğini kendisi seçer (alıcı sabitlenmez — açık kaynak).
 *
 * 1) ÇÖKME KORUMASI. Oturum kaydı (native storage/SessionRecorder, dosya [recordingFile]) her sahne açılışında baştan
 *    yazılır; çökmeden sonra uygulama yeniden açılınca kanıt silinmesin diye süreç başında ([SimpleSketchApp]) önceki
 *    oturumun düzgün kapanıp kapanmadığına bakılır, kapanmadıysa kayıt [PREV_REC]'e TAŞINIR ve ilk açılan ekranda soru sorulur.
 *
 *    Normal çıkış saptaması — "uygulama ÖN PLANDA iken öldü mü": işaret dosyası ([ALIVE]) uygulamanın İLK etkinliği
 *    görünür olunca (onStart, sayaç 0→1) yazılır, SON etkinlik görünmez olunca (onStop, 1→0; yapılandırma değişikliği
 *    hariç) silinir. Android'de "süreç düzgün bitti" geri çağrısı yoktur (onDestroy garantisiz; arka planda süreç
 *    sessizce öldürülür), ama onStop ön plandan çıkışta güvenilir biçimde çağrılır. Böylece arka planda bellek için
 *    öldürülme / kullanıcının son uygulamalardan kaydırması / onPause sonrası kapanış YANLIŞ ALARM VERMEZ (işaret zaten
 *    silinmiştir); ön planda çökme / ANR / donup kapatılma işareti geride bırakır. onPause kullanılmadı: çoklu pencere ve
 *    üstte yarı saydam pencere varken de çağrılır, kullanıcı hâlâ çizerken.
 *
 *    API 30+ (minSdk 24 olduğu için koşullu): ApplicationExitInfo ile Android'in bildirdiği GERÇEK neden okunur ve rapora
 *    yazılır. İşaret varken neden zararsızsa (bellek, kullanıcının "Durmaya zorla"sı, güncelleme, izin değişikliği…)
 *    soru SORULMAZ; işaret yokken de neden CRASH / CRASH_NATIVE / ANR ise (arka planda çökme) sorulur.
 *    API < 30: yalnız işaret dosyası. Java çökmelerinde ayrıca yığın izi yazılır ([JAVA_CRASH]).
 *
 * 2) ≡ → Hata Bildir: açıklama + onay ekranı (raporda ne var) → oturum kaydına MARK satırı → zip (cache/bugreport/) →
 *    FileProvider ile ACTION_SEND (application/zip). Masaüstünde: SS_REPLAY=session.ssrec ./test_solver --only test_replay_file
 *    (MARK yeri raporlanır; SS_REPLAY_STOP_AT_MARK=1 orada durur).
 *
 * 3) DÖNDÜRÜLEN KAYIT (2026-12-01): native kayıt ~8 MB'ı aşınca güvenli bir anda [REC] → [REC_PART] taşınır ve yeni
 *    [REC] o anki sahne + durumla başlar (en çok 2 dosya). Parça YALNIZ aynı oturumun devamıdır: yeni oturumda native
 *    taraf siler; çökmede [PREV_PART]'a taşınır, normal açılışta silinir. Her parça tek başına oynatılabilir.
 */
object BugReport {
    private const val ALIVE = "session.alive"            // filesDir: ön plan işareti (pid + zaman)
    private const val REC = "session.ssrec"              // harici dosya dizini: native oturum kaydı
    private const val PREV_REC = "session.prev.ssrec"    // harici dosya dizini: beklenmedik kapanan oturumun kaydı
    // Döndürülen kaydın bir önceki parçası (native SessionRecorder::partPath ile AYNI ad: "….ssrec" → "….part1.ssrec").
    private const val REC_PART = "session.part1.ssrec"
    private const val PREV_PART = "session.prev.part1.ssrec"
    private const val PREV_INFO = "session.prev.txt"     // filesDir: o kapanışın özeti (neden, yığın izi)
    private const val JAVA_CRASH = "last_crash.txt"      // filesDir: yakalanmayan Java istisnasının yığın izi
    private const val PREFS = "SimpleSketchPrefs"
    private const val KEY_LAST_EXIT_TS = "bugreport_last_exit_ts"
    const val CONTACT_EMAIL = "developer.sumercan@gmail.com"   // PRIVACY.md ve mağaza sayfasıyla aynı
    private const val REPORT_DIR = "bugreport"           // cacheDir altında; res/xml/file_paths.xml ile aynı
    private const val MAX_TRACE_BYTES = 256 * 1024

    @Volatile private var crashPromptPending = false
    private var startedActivities = 0

    /** Native oturum kaydının yolu (NativeLib / MyGLRenderer de bunu kullanır). Harici depolama yoksa null: kayıt yok. */
    fun recordingFile(context: Context): File? = context.getExternalFilesDir(null)?.let { File(it, REC) }
    private fun prevRecordingFile(context: Context): File? = context.getExternalFilesDir(null)?.let { File(it, PREV_REC) }
    private fun recordingPartFile(context: Context): File? = context.getExternalFilesDir(null)?.let { File(it, REC_PART) }
    private fun prevPartFile(context: Context): File? = context.getExternalFilesDir(null)?.let { File(it, PREV_PART) }

    fun onProcessStart(app: Application) {
        try { inspectPreviousSession(app) } catch (_: Exception) {}
        installJavaCrashHandler(app)
        app.registerActivityLifecycleCallbacks(object : Application.ActivityLifecycleCallbacks {
            override fun onActivityStarted(activity: Activity) {
                if (startedActivities++ == 0) writeAliveMarker(app)
            }
            override fun onActivityStopped(activity: Activity) {
                if (startedActivities > 0) startedActivities--
                if (startedActivities == 0 && !activity.isChangingConfigurations) File(app.filesDir, ALIVE).delete()
            }
            override fun onActivityCreated(activity: Activity, savedInstanceState: Bundle?) {}
            override fun onActivityResumed(activity: Activity) {}
            override fun onActivityPaused(activity: Activity) {}
            override fun onActivitySaveInstanceState(activity: Activity, outState: Bundle) {}
            override fun onActivityDestroyed(activity: Activity) {}
        })
    }

    private fun writeAliveMarker(context: Context) {
        try { File(context.filesDir, ALIVE).writeText("${android.os.Process.myPid()}\n${System.currentTimeMillis()}\n") } catch (_: Exception) {}
    }

    private fun installJavaCrashHandler(context: Context) {
        val previous = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { thread, e ->
            try {
                val sw = StringWriter()
                e.printStackTrace(PrintWriter(sw))
                File(context.filesDir, JAVA_CRASH).writeText("${stamp(System.currentTimeMillis())}  iş parçacığı: ${thread.name}\n$sw")
            } catch (_: Throwable) {}
            previous?.uncaughtException(thread, e)
        }
    }

    // ── Önceki süreç nasıl bitti? ────────────────────────────────────────────

    private class ExitSummary(val reason: Int, val timestamp: Long, val text: String, val trace: String?)

    private val ALARM_REASONS_WITH_MARKER = setOf(0 /*UNKNOWN*/, 2 /*SIGNALED*/, 4 /*CRASH*/, 5 /*CRASH_NATIVE*/, 6 /*ANR*/,
                                                   7 /*INITIALIZATION_FAILURE*/, 9 /*EXCESSIVE_RESOURCE_USAGE*/)
    private val CRASH_REASONS = setOf(4, 5, 6)

    private fun reasonName(r: Int) = when (r) {
        0 -> "UNKNOWN (bilinmiyor)"; 1 -> "EXIT_SELF (uygulama kendisi çıktı)"; 2 -> "SIGNALED (sinyalle öldürüldü)"
        3 -> "LOW_MEMORY (bellek için kapatıldı)"; 4 -> "CRASH (Java çökmesi)"; 5 -> "CRASH_NATIVE (C++ çökmesi)"
        6 -> "ANR (yanıt vermedi)"; 7 -> "INITIALIZATION_FAILURE"; 8 -> "PERMISSION_CHANGE"; 9 -> "EXCESSIVE_RESOURCE_USAGE"
        10 -> "USER_REQUESTED (durmaya zorlandı)"; 11 -> "USER_STOPPED"; 12 -> "DEPENDENCY_DIED"; 13 -> "OTHER"
        14 -> "FREEZER"; 15 -> "PACKAGE_STATE_CHANGE"; 16 -> "PACKAGE_UPDATED (güncellendi)"
        else -> "kod $r"
    }

    /** API 30+: önceki süreçlerin çıkış kayıtlarından [pid]'e (yoksa en yeniye) ait olanı; daha önce görülmüşse null. */
    private fun lastExit(context: Context, pid: Int, lastSeen: Long): ExitSummary? {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.R) return null
        val am = context.getSystemService(ActivityManager::class.java) ?: return null
        val list = try { am.getHistoricalProcessExitReasons(context.packageName, 0, 8) } catch (_: Exception) { return null }
        val info: ApplicationExitInfo = (if (pid > 0) list.firstOrNull { it.pid == pid } else null)
            ?: list.firstOrNull() ?: return null
        if (info.timestamp <= lastSeen) return null
        val text = buildString {
            append("Android'in bildirdiği neden: ").append(reasonName(info.reason)).append('\n')
            append("Zaman: ").append(stamp(info.timestamp)).append('\n')
            append("Durum / sinyal: ").append(info.status).append('\n')
            append("Açıklama: ").append(info.description ?: "-").append('\n')
            append("Önem: ").append(info.importance).append(" (100 = ön plan)\n")
            append("Bellek: pss ").append(info.pss).append(" KB, rss ").append(info.rss).append(" KB\n")
        }
        // ANR'de iş parçacığı yığınları metin olarak gelir (C++ çökmesinde ikili tombstone: alınmaz).
        val trace = if (info.reason == ApplicationExitInfo.REASON_ANR) try {
            info.traceInputStream?.use { s ->
                val buf = ByteArray(MAX_TRACE_BYTES)
                var n = 0
                while (n < buf.size) { val r = s.read(buf, n, buf.size - n); if (r < 0) break; n += r }
                String(buf, 0, n, Charsets.UTF_8)
            }
        } catch (_: Exception) { null } else null
        return ExitSummary(info.reason, info.timestamp, text, trace)
    }

    private fun inspectPreviousSession(context: Context) {
        val marker = File(context.filesDir, ALIVE)
        val wasForeground = marker.exists()
        val markerPid = if (wasForeground) try { marker.readLines().firstOrNull()?.trim()?.toInt() ?: -1 } catch (_: Exception) { -1 } else -1
        marker.delete()
        val javaCrashFile = File(context.filesDir, JAVA_CRASH)
        val javaCrash = if (javaCrashFile.exists()) try { javaCrashFile.readText() } catch (_: Exception) { null } else null
        javaCrashFile.delete()

        val prefs = context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)
        val lastSeen = prefs.getLong(KEY_LAST_EXIT_TS, 0L)
        val exit = lastExit(context, markerPid, lastSeen)
        if (exit != null) prefs.edit().putLong(KEY_LAST_EXIT_TS, exit.timestamp).apply()

        val unexpected = when {
            wasForeground -> exit == null || exit.reason in ALARM_REASONS_WITH_MARKER
            // İşaret yok ama Android çökme diyor (arka planda çökme). lastSeen == 0: bu özelliğin İLK açılışı — eski bir
            // kaydı, o zamandan beri başka oturumlar yazılmış olabilecek bir kayıtla eşleştirme.
            else -> exit != null && exit.reason in CRASH_REASONS && lastSeen != 0L
        }
        val rec = recordingFile(context)
        val prev = prevRecordingFile(context)
        val part = recordingPartFile(context)
        val prevPart = prevPartFile(context)
        if (!unexpected) {
            // Önceki çökmenin kanıtı yalnız çökmeden HEMEN SONRAKİ açılışta rapora girer; sonraki ilgisiz elle raporlara
            // bayat kapanma nedeni / kayıt karışmasın.
            prev?.delete()
            prevPart?.delete()
            File(context.filesDir, PREV_INFO).delete()
            return
        }

        if (rec != null && prev != null && rec.length() > 0) {
            prev.delete()
            if (!rec.renameTo(prev)) try { rec.copyTo(prev, overwrite = true) } catch (_: Exception) {}
        }
        // Aynı oturumun daha eski parçası da prev tarafına (yoksa eski bir çökmeden kalan prev parçası silinir: karışmasın).
        if (prevPart != null) {
            prevPart.delete()
            if (part != null && part.length() > 0 && !part.renameTo(prevPart))
                try { part.copyTo(prevPart, overwrite = true); part.delete() } catch (_: Exception) {}
        }
        val info = buildString {
            append("Saptandı: ").append(stamp(System.currentTimeMillis())).append('\n')
            append("Ön planda iken kapandı: ").append(if (wasForeground) "evet" else "hayır (arka planda)").append('\n')
            if (exit != null) append(exit.text)
            else append(if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) "Android çıkış kaydı bulunamadı.\n"
                        else "Android çıkış nedeni bu sürümde okunamıyor (API ${Build.VERSION.SDK_INT} < 30).\n")
            if (javaCrash != null) append("\n--- Java yığın izi ---\n").append(javaCrash).append('\n')
            if (exit?.trace != null) append("\n--- ANR iş parçacığı yığınları (Android) ---\n").append(exit.trace).append('\n')
        }
        try { File(context.filesDir, PREV_INFO).writeText(info) } catch (_: Exception) {}
        crashPromptPending = true
    }

    // ── Arayüz ───────────────────────────────────────────────────────────────

    /**
     * Önceki oturum beklenmedik kapandıysa (süreç başında saptandı) bir kez sorar. Etkinliklerin onResume'unda çağrılır;
     * hangisi önce görünürse o sorar. [sceneJson] / [mark]: yalnız çizim ekranında (native sahne orada).
     */
    fun maybePromptAfterCrash(activity: Activity, sceneJson: (() -> String)? = null, mark: ((String) -> Unit)? = null) {
        if (!crashPromptPending) return
        crashPromptPending = false
        dialogBuilder(activity)
            .setTitle(R.string.bug_crash_title)
            .setMessage(R.string.bug_crash_message)
            .setPositiveButton(R.string.action_yes) { _, _ -> showReportDialog(activity, sceneJson, mark, afterCrash = true) }
            .setNegativeButton(R.string.action_no, null)
            .show()
    }

    /** ≡ → Hata Bildir (ve çökme sorusunda "Evet"): açıklama + raporda ne olduğu + Gönder. */
    fun showReportDialog(activity: Activity, sceneJson: (() -> String)?, mark: ((String) -> Unit)?, afterCrash: Boolean = false) {
        // Görünümler diyaloğun temalı bağlamıyla kurulur: yazı renkleri koyu yüzeye uysun (etkinliğin açık temasına değil).
        val builder = dialogBuilder(activity)
        val ctx = builder.context
        val dp = activity.resources.displayMetrics.density
        val pad = (20 * dp).toInt()
        val rec = recordingFile(activity)?.takeIf { it.length() > 0 }
        val prev = prevRecordingFile(activity)?.takeIf { it.length() > 0 }
        val part = recordingPartFile(activity)?.takeIf { it.length() > 0 }
        val prevPart = prevPartFile(activity)?.takeIf { it.length() > 0 }
        val prevInfo = File(activity.filesDir, PREV_INFO).takeIf { it.exists() }

        val items = mutableListOf<String>()
        if (sceneJson != null) items += activity.getString(R.string.bug_item_scene)
        if (rec != null) items += activity.getString(R.string.bug_item_recording)
        if (part != null) items += activity.getString(R.string.bug_item_recording_older)
        if (prev != null) items += activity.getString(R.string.bug_item_prev_recording)
        if (prevPart != null) items += activity.getString(R.string.bug_item_prev_recording_older)
        if (prevInfo != null) items += activity.getString(R.string.bug_item_exit_reason)
        items += activity.getString(R.string.bug_item_note)
        items += activity.getString(R.string.bug_item_device)
        val consent = activity.getString(R.string.bug_consent_header) + "\n" + items.joinToString("\n") { "• $it" } +
            "\n\n" + activity.getString(R.string.bug_consent_privacy) +
            "\n\n" + activity.getString(R.string.bug_contact, CONTACT_EMAIL)

        // Yazı renkleri açıkça paletten: koyu yüzeyde etkinliğin (açık) temasından gelen soluk renk okunmuyordu.
        val textColor = ctx.getColor(R.color.sketch_text)
        val mutedColor = ctx.getColor(R.color.sketch_text_muted)
        val box = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(pad, pad / 2, pad, 0) }
        box.addView(TextView(ctx).apply {
            text = activity.getString(if (afterCrash) R.string.bug_prompt_after_crash else R.string.bug_prompt)
            setTextColor(textColor); textSize = 15f
        })
        val input = SketchDialogs.styleEditText(EditText(ctx).apply {
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_FLAG_MULTI_LINE or InputType.TYPE_TEXT_FLAG_CAP_SENTENCES
            minLines = 3; maxLines = 8; gravity = Gravity.TOP or Gravity.START
            hint = activity.getString(R.string.bug_note_hint)
        })
        box.addView(input)
        box.addView(TextView(ctx).apply { text = consent; setPadding(0, pad / 2, 0, 0); setTextColor(mutedColor); textSize = 14f; setTextIsSelectable(true) })
        val scroll = ScrollView(ctx).apply { addView(box) }

        builder
            .setTitle(R.string.menu_report_bug)
            .setView(scroll)
            .setPositiveButton(R.string.action_send) { _, _ ->
                val note = input.text.toString().trim()
                // Kayıtta hatanın bildirildiği yer (diyalog açıkken sahne değişmez: menüye basılan anla aynı durum).
                try { mark?.invoke(note) } catch (_: Exception) {}
                val scene = try { sceneJson?.invoke() } catch (_: Exception) { null }
                Thread {
                    val zip = try { buildZip(activity, note, scene, afterCrash) } catch (_: Exception) { null }
                    activity.runOnUiThread {
                        if (zip == null) Toast.makeText(activity, R.string.bug_zip_failed, Toast.LENGTH_SHORT).show()
                        else share(activity, zip, note)
                    }
                }.start()
            }
            .setNegativeButton(R.string.action_cancel, null)
            .show()
    }

    /** Uygulamanın koyu "blueprint" diyalog stili (SketchDialogs.kt), hangi etkinlikten açılırsa açılsın. */
    private fun dialogBuilder(activity: Activity) = SketchDialogs.builder(activity)

    // ── Zip + paylaşım ───────────────────────────────────────────────────────

    private fun buildZip(context: Context, note: String, scene: String?, afterCrash: Boolean): File {
        val dir = File(context.cacheDir, REPORT_DIR).apply { mkdirs() }
        // Eski raporlar: paylaşılan uygulama dosyayı hâlâ okuyor olabilir, hemen silme; bir günden eskileri temizle.
        val now = System.currentTimeMillis()
        dir.listFiles()?.forEach { if (now - it.lastModified() > 24 * 3600 * 1000L) it.delete() }
        val zip = File(dir, "simplesketch-bugreport-" + SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(Date(now)) + ".zip")
        val rec = recordingFile(context)?.takeIf { it.length() > 0 }
        val prev = prevRecordingFile(context)?.takeIf { it.length() > 0 }
        val part = recordingPartFile(context)?.takeIf { it.length() > 0 }
        val prevPart = prevPartFile(context)?.takeIf { it.length() > 0 }
        val prevInfo = File(context.filesDir, PREV_INFO).takeIf { it.exists() }
        ZipOutputStream(zip.outputStream().buffered()).use { z ->
            fun text(name: String, s: String) { z.putNextEntry(ZipEntry(name)); z.write(s.toByteArray(Charsets.UTF_8)); z.closeEntry() }
            // Kayıt bu arada döndürülmüş (dosya taşınmış) olabilir: yoksa atlanır, rapor yine hazırlanır.
            fun file(name: String, f: File) {
                val input = try { f.inputStream() } catch (_: Exception) { return }
                z.putNextEntry(ZipEntry(name)); input.use { it.copyTo(z) }; z.closeEntry()
            }
            val report = buildString {
                append("SimpleSketch hata raporu\n")
                append("Tür: ").append(if (afterCrash) "beklenmedik kapanış sonrası" else "kullanıcı bildirimi (≡ → Hata Bildir)").append('\n')
                append("Tarih: ").append(stamp(now)).append("\n\n")
                append("Açıklama:\n").append(note.ifEmpty { "(boş)" }).append("\n\n")
                append("Uygulama: ").append(BuildConfig.VERSION_NAME).append(" (").append(BuildConfig.VERSION_CODE).append("), git ")
                    .append(BuildConfig.GIT_HASH).append(", ").append(BuildConfig.BUILD_TYPE).append('\n')
                append("Cihaz: ").append(Build.MANUFACTURER).append(' ').append(Build.MODEL).append('\n')
                append("Android: ").append(Build.VERSION.RELEASE).append(" (API ").append(Build.VERSION.SDK_INT).append(")\n")
                append("İşlemci mimarisi: ").append(Build.SUPPORTED_ABIS.firstOrNull() ?: "-").append('\n')
                append("\nDosyalar: report.txt")
                if (scene != null) append(", scene.json (").append(scene.length).append(" karakter)")
                if (part != null) append(", session.part1.ssrec (").append(part.length()).append(" bayt)")
                if (rec != null) append(", session.ssrec (").append(rec.length()).append(" bayt)")
                if (prevPart != null) append(", session.prev.part1.ssrec (").append(prevPart.length()).append(" bayt)")
                if (prev != null) append(", session.prev.ssrec (").append(prev.length()).append(" bayt)")
                append("\nOynatma (masaüstü, tests/solver_test): SS_REPLAY=session.ssrec SS_REPLAY_VERBOSE=1 ./test_solver --only test_replay_file\n")
                if (part != null || prevPart != null) {
                    append("Parça sırası (kayıt ~8 MB'ta döndürülür, en çok 2 dosya tutulur): ")
                    if (part != null) append("session.part1.ssrec (daha eski) → session.ssrec (en yeni)")
                    if (part != null && prevPart != null) append("; ")
                    if (prevPart != null) append("session.prev.part1.ssrec (daha eski) → session.prev.ssrec (en yeni)")
                    append("\nHer parça TEK BAŞINA oynatılır (başlığı o anki sahne, ayarlar, kamera, geri al geçmişi ve seçimle başlar); " +
                           "\"PART n\" satırı oturumun kaçıncı parçası olduğunu söyler — n > 1 ise oturumun başı ve daha eski parçalar " +
                           "artık yok. Ardışık iki parça arka arkaya oynatılmaz: her birini ayrı SS_REPLAY ile oynatın; daha eski " +
                           "parçanın son sahnesi sonrakinin SCENE satırıyla aynıdır.\n")
                }
                if (prevInfo != null) append("\n--- Önceki oturumun beklenmedik kapanışı ---\n").append(prevInfo.readText())
            }
            text("report.txt", report)
            if (scene != null) text("scene.json", scene)
            if (part != null) file("session.part1.ssrec", part)
            if (rec != null) file("session.ssrec", rec)
            if (prevPart != null) file("session.prev.part1.ssrec", prevPart)
            if (prev != null) file("session.prev.ssrec", prev)
        }
        return zip
    }

    private fun share(activity: Activity, zip: File, note: String) {
        try {
            val uri = FileProvider.getUriForFile(activity, BuildConfig.APPLICATION_ID + ".fileprovider", zip)
            val send = Intent(Intent.ACTION_SEND).apply {
                type = "application/zip"
                putExtra(Intent.EXTRA_STREAM, uri)
                // E-posta uygulamaları "Kime" alanını doldurur; diğerleri (mesajlaşma, dosya) yok sayar.
                putExtra(Intent.EXTRA_EMAIL, arrayOf(CONTACT_EMAIL))
                putExtra(Intent.EXTRA_SUBJECT, activity.getString(R.string.bug_share_subject, BuildConfig.VERSION_NAME, BuildConfig.GIT_HASH))
                putExtra(Intent.EXTRA_TEXT, note.ifEmpty { activity.getString(R.string.bug_share_text) })
                clipData = ClipData.newRawUri("", uri)
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
            }
            activity.startActivity(Intent.createChooser(send, activity.getString(R.string.bug_share_chooser)))
        } catch (_: Exception) {
            Toast.makeText(activity, R.string.bug_share_failed, Toast.LENGTH_SHORT).show()
        }
    }

    private fun stamp(ms: Long) = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(Date(ms))
}
