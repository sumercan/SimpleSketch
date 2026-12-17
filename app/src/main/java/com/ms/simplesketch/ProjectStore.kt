package com.ms.simplesketch

import android.content.Context
import android.net.Uri
import android.provider.DocumentsContract
import android.provider.OpenableColumns
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * Takip edilen proje dosyalarının TEK kaynağı.
 *
 * Aynı SharedPreferences listesini hem [ProjectPickerActivity] hem [ProjectManager]
 * okuyup yazıyordu; iki kopya ayrışmasın diye tüm SAF/liste işleri burada toplandı.
 * Buradaki hiçbir fonksiyon istisna fırlatmaz — SAF sağlayıcıları (Drive, USB, silinmiş
 * dosya) her çağrıda patlayabilir; hata durumu null/false olarak döner.
 */
object ProjectStore {

    private const val PREFS = "SimpleSketchPrefs"
    private const val KEY_URIS = "project_uris"

    const val EXTENSION = ".json"

    /** Bir projenin listede göstermek için gereken bilgisi. */
    data class ProjectInfo(
        val uri: Uri,              // takip listesindeki URI (liste anahtarı)
        val accessUri: Uri,        // okuma/yazma için kullanılacak URI (bkz. [info])
        val displayName: String,   // uzantısız, kullanıcıya gösterilen ad
        val fileName: String,      // uzantılı gerçek dosya adı
        val size: Long,
        val lastModified: Long,
        val exists: Boolean
    )

    // --- Takip listesi ---

    fun trackedUris(context: Context): List<Uri> {
        val str = prefs(context).getString(KEY_URIS, "") ?: ""
        return if (str.isEmpty()) emptyList() else str.split("\n").map { Uri.parse(it) }
    }

    fun add(context: Context, uri: Uri) {
        write(context, listOf(uri) + trackedUris(context).filter { it != uri })
    }

    fun remove(context: Context, uri: Uri) {
        write(context, trackedUris(context).filter { it != uri })
    }

    /** Yeniden adlandırma URI'yi değiştirirse listedeki SIRAYI koruyarak değiştirir. */
    fun replace(context: Context, old: Uri, new: Uri) {
        if (old == new) return
        val updated = trackedUris(context)
            .map { if (it == old) new else it }
            .distinct()
        write(context, updated)
    }

    private fun write(context: Context, uris: List<Uri>) {
        prefs(context).edit().putString(KEY_URIS, uris.joinToString("\n") { it.toString() }).apply()
    }

    private fun prefs(context: Context) =
        context.getSharedPreferences(PREFS, Context.MODE_PRIVATE)

    // --- Dosya bilgisi ---

    /**
     * Dosya bilgisini okur. Belge URI'si doğrudan okunamıyorsa (tek-dosya izni kaybolmuş
     * olabilir) onu KAPSAYAN klasör izni üzerinden yeniden dener; bu durumda dönen
     * [ProjectInfo.accessUri] ağaç tabanlı URI olur ve dosya yine kullanılabilir.
     */
    fun info(context: Context, uri: Uri): ProjectInfo {
        query(context, uri)?.let { return it.copy(uri = uri, accessUri = uri) }
        treeDocumentUriFor(context, uri)?.let { treeUri ->
            query(context, treeUri)?.let { return it.copy(uri = uri, accessUri = treeUri) }
        }
        val fileName = fileNameFromUri(uri)
        return ProjectInfo(
            uri = uri,
            accessUri = uri,
            displayName = fileName.removeSuffix(EXTENSION),
            fileName = fileName,
            size = -1,
            lastModified = 0,
            exists = false
        )
    }

    private fun query(context: Context, uri: Uri): ProjectInfo? {
        var name: String? = null
        var size = -1L
        var modified = 0L
        var found = false
        try {
            context.contentResolver.query(uri, null, null, null, null)?.use { c ->
                if (c.moveToFirst()) {
                    found = true
                    c.getColumnIndex(OpenableColumns.DISPLAY_NAME)
                        .takeIf { it != -1 }?.let { name = c.getString(it) }
                    c.getColumnIndex(OpenableColumns.SIZE)
                        .takeIf { it != -1 && !c.isNull(it) }?.let { size = c.getLong(it) }
                    c.getColumnIndex(DocumentsContract.Document.COLUMN_LAST_MODIFIED)
                        .takeIf { it != -1 && !c.isNull(it) }?.let { modified = c.getLong(it) }
                }
            }
        } catch (_: Exception) { /* sağlayıcı erişilemez */ }
        if (!found) return null

        val fileName = name ?: fileNameFromUri(uri)
        return ProjectInfo(
            uri = uri,
            accessUri = uri,
            displayName = fileName.removeSuffix(EXTENSION),
            fileName = fileName,
            size = size,
            lastModified = modified,
            exists = true
        )
    }

    private fun fileNameFromUri(uri: Uri): String =
        uri.lastPathSegment?.substringAfterLast('/') ?: "?"

    fun displayName(context: Context, uri: Uri?): String? {
        uri ?: return null
        val i = info(context, uri)
        return if (i.exists) i.fileName else null
    }

    // --- Klasör (ağaç) izinleri ---

    /**
     * Bu belgeyi KAPSAYAN kalıcı klasör izni varsa, belgenin ağaç tabanlı URI'sini döner.
     *
     * NEDEN GEREKLİ: ACTION_OPEN_DOCUMENT ile alınan izin TEK bir belge URI'sine bağlıdır.
     * Yeniden adlandırma belge kimliğini (dosya yolunu) değiştirdiği için yeni URI o izinle
     * KAPSANMAZ — dosya fiziksel olarak yeniden adlandırılır ama uygulama erişimini kaybeder
     * (logcat: "Permission Denial ... requires ACTION_OPEN_DOCUMENT"). Klasör izni altında
     * yapılan yeniden adlandırmada ise yeni URI de aynı ağacın altında kaldığı için erişim korunur.
     */
    fun treeDocumentUriFor(context: Context, uri: Uri): Uri? {
        if (DocumentsContract.isTreeUri(uri)) return uri
        val docId = try { DocumentsContract.getDocumentId(uri) } catch (_: Exception) { return null }
        for (permission in context.contentResolver.persistedUriPermissions) {
            val tree = permission.uri
            if (!permission.isWritePermission) continue
            if (tree.authority != uri.authority) continue
            if (!DocumentsContract.isTreeUri(tree)) continue
            val treeId = try {
                DocumentsContract.getTreeDocumentId(tree)
            } catch (_: Exception) { continue }
            if (docId == treeId || docId.startsWith("$treeId/")) {
                return DocumentsContract.buildDocumentUriUsingTree(tree, docId)
            }
        }
        return null
    }

    /**
     * Yeniden adlandırma bu belgenin URI'sini DEĞİŞTİRİR mi?
     *
     * Belge kimliği yol tabanlıysa ("primary:Documents/a.json" gibi) ad değişince kimlik de
     * değişir ve tek-dosya izni geçersiz kalır — bu durumda klasör izni şart. Kimlik opak/
     * sayısal ise (İndirilenler sağlayıcısında "13" gibi) URI sabit kalır, izin korunur.
     */
    fun renameChangesUri(uri: Uri): Boolean = try {
        DocumentsContract.getDocumentId(uri).contains('/')
    } catch (_: Exception) { true }

    /** Klasör seçicinin doğru yerde açılması için üst klasörün URI'si (yalnızca ipucu). */
    fun parentFolderUri(uri: Uri): Uri? = try {
        val docId = DocumentsContract.getDocumentId(uri)
        val parentId = docId.substringBeforeLast('/', "")
        if (parentId.isEmpty()) null
        else DocumentsContract.buildDocumentUri(uri.authority, parentId)
    } catch (_: Exception) { null }

    // --- Dosya işlemleri ---

    /**
     * Dosyayı yeniden adlandırır. Dönen değer yeni URI'dir; sağlayıcı belge kimliğini
     * değiştirmediyse eski URI geri döner. Desteklenmiyorsa/başarısızsa null.
     *
     * [uri] tercihen [treeDocumentUriFor] ile elde edilmiş ağaç tabanlı URI olmalı; aksi
     * halde dosya yeniden adlandırılır ama yeni URI'ye erişim kaybedilir.
     */
    fun rename(context: Context, uri: Uri, newDisplayName: String): Uri? = try {
        val renamed = DocumentsContract.renameDocument(
            context.contentResolver, uri, newDisplayName
        )
        val result = renamed ?: uri
        if (result != uri) {
            // Yeni URI için kalıcı izni almaya çalış; sağlayıcı zaten devretmiş olabilir.
            try {
                context.contentResolver.takePersistableUriPermission(
                    result,
                    android.content.Intent.FLAG_GRANT_READ_URI_PERMISSION or
                        android.content.Intent.FLAG_GRANT_WRITE_URI_PERMISSION
                )
            } catch (_: Exception) { }
        }
        result
    } catch (_: Exception) { null }

    /** Dosyayı cihazdan siler. */
    fun delete(context: Context, uri: Uri): Boolean {
        try {
            if (DocumentsContract.deleteDocument(context.contentResolver, uri)) return true
        } catch (_: Exception) { }
        return try {
            context.contentResolver.delete(uri, null, null) > 0
        } catch (_: Exception) { false }
    }

    // --- Kaydedilmemiş çizim (taslak) ---
    //
    // Adsız çizim her onPause'da uygulamanın kendi klasörüne yazılır (TEK yuva). Eskiden
    // bu dosyaya yalnızca süreç arka planda öldürülünce ulaşılıyordu: uygulamayı kendisi
    // kapatan kullanıcı çizimini göremiyor, ilk "Yeni Çizim" de onu siliyordu
    // (2026-10-08, kullanıcı sordu). Artık açılış ekranında kart olarak görünür ve onu
    // ezecek her yol (Yeni Çizim, Temizle) önce sorar.

    private const val DRAFT_FILE = "autosave.json"

    /** MainActivity intent'i: proje yerine bekleyen taslağı aç. */
    const val EXTRA_RESUME_DRAFT = "resume_draft"

    /** MainActivity intent'i: rehberli ilk çizim ("Deneyerek öğren", bkz. Tutorial). Hiçbir yere kaydetmez. */
    const val EXTRA_TUTORIAL = "tutorial"
    /** EXTRA_TUTORIAL ile: ilk çizim yerine "Yardımcı araçlar" alıştırması (bkz. ToolsTutorial). */
    const val EXTRA_TUTORIAL_TOOLS = "tutorial_tools"
    /** Rehber bitince geri açılacak çizimin intent'i (çizim ekranından başlatıldıysa). */
    const val EXTRA_TUTORIAL_RETURN = "tutorial_return"

    fun draftFile(context: Context): File = File(context.filesDir, DRAFT_FILE)

    /**
     * Uygulamanın KENDİ kaydı boş bir sahne mi? (JsonSerializer anahtarları sıralı yazar;
     * boş sahne `..."shapes":[]}` ile biter.) Boş sahne taslak sayılmaz.
     */
    fun isEmptyScene(data: String): Boolean = data.contains("\"shapes\":[]")

    /** Bekleyen bir taslak varsa son değişiklik zamanı, yoksa (ya da boşsa) null. */
    fun draftModified(context: Context): Long? = try {
        val f = draftFile(context)
        when {
            !f.isFile || f.length() == 0L -> null
            // Boş bir sahnenin kaydı birkaç yüz bayttır; büyük dosyayı okumaya gerek yok.
            f.length() < 4096 && isEmptyScene(f.readText()) -> null
            else -> f.lastModified()
        }
    } catch (_: Exception) { null }

    fun deleteDraft(context: Context) {
        try { draftFile(context).delete() } catch (_: Exception) { }
    }

    // --- Biçimlendirme ---

    /** Kullanıcının girdiği adı geçerli bir dosya adına çevirir (uzantı dahil). */
    fun toFileName(rawName: String): String {
        val cleaned = rawName.trim()
            .replace(Regex("[/\\\\:*?\"<>|]"), "_")
            .removeSuffix(EXTENSION)
        return cleaned + EXTENSION
    }

    fun formatMeta(context: Context, info: ProjectInfo): String {
        if (!info.exists) return context.getString(R.string.file_missing)
        val parts = mutableListOf<String>()
        if (info.size >= 0) parts += formatSize(context, info.size)
        if (info.lastModified > 0) parts += formatDate(context, info.lastModified)
        return parts.joinToString("  ·  ")
    }

    // Tarih ve boyut ARAYÜZ DİLİNİN biçimiyle (ay adı, ondalık ayırıcı): uygulama içi dil seçimi
    // sistem dilinden farklı olabilir, o yüzden Locale.getDefault() değil etkinliğin yapılandırması.
    private fun uiLocale(context: Context): Locale = context.resources.configuration.locales[0]

    fun formatDate(context: Context, millis: Long): String =
        SimpleDateFormat("d MMM yyyy  HH:mm", uiLocale(context)).format(Date(millis))

    private fun formatSize(context: Context, bytes: Long): String = when {
        bytes < 1024 -> "$bytes B"
        bytes < 1024 * 1024 -> String.format(uiLocale(context), "%.1f KB", bytes / 1024.0)
        else -> String.format(uiLocale(context), "%.1f MB", bytes / (1024.0 * 1024.0))
    }
}
