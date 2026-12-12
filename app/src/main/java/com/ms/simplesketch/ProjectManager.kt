package com.ms.simplesketch

import android.content.Context
import android.net.Uri
import android.widget.Toast
import java.io.File

/**
 * Çizim ekranının (MainActivity) dosya işleri: kaydet/yükle/otomatik kaydet.
 * Takip listesi ve SAF ayrıntıları [ProjectStore]'da.
 *
 * Proje SİLME burada DEĞİL (kullanıcı isteği 2026-09-03): silme, açılış
 * ekranındaki proje kartının ⋮ menüsünde — çizim ekranında dururken hem
 * kopyaydı hem de yanlışlıkla basılmaya açıktı.
 */
class ProjectManager(private val context: Context, private val nativeLib: NativeLib) {

    var currentProjectUri: Uri? = null

    /**
     * Adsız sahne taslak yuvasına (autosave.json) yazılabilir mi? Bir DOSYA açılırken
     * false: yükleme tamamlanana kadar currentProjectUri henüz null'dır ve bu arada gelen
     * bir onPause, açılmakta olan dosyanın içeriğini ya da (açılış başarısızsa) boş
     * sahneyi bekleyen taslağın ÜZERİNE yazardı.
     */
    var draftWritable = true

    // --- Dosya I/O ---

    /**
     * Sahneyi dosyaya yazar; YALNIZCA gerçekten yazıldıysa true döner. Hata
     * durumunda uyarıyı kendisi gösterir — çağıran "Kaydedildi" demeden önce sonuca
     * bakmalı (eskiden hata uyarısının hemen ardından yine "Kaydedildi" çıkıyordu).
     */
    fun saveToUri(uri: Uri, quiet: Boolean = false): Boolean {
        try {
            val data = nativeLib.saveProject()
            val out = context.contentResolver.openOutputStream(uri, "wt")
                ?: throw java.io.IOException("openOutputStream: null")
            out.use { it.write(data.toByteArray()) }
            nativeLib.markPersisted(data)
            return true
        } catch (e: Exception) {
            if (!quiet) Toast.makeText(context, context.getString(R.string.toast_save_error, e.message ?: ""), Toast.LENGTH_SHORT).show()
            return false
        }
    }

    /**
     * Dosyayı metin olarak okur; [MAX_PROJECT_BYTES]'tan büyükse null döner.
     * Sınır yoksa kullanıcının yanlışlıkla seçtiği dev bir dosya (video, arşiv)
     * belleğe tamamen okunup uygulamayı OutOfMemoryError ile çökertirdi.
     */
    fun readTextFromUri(uri: Uri): String? = try {
        context.contentResolver.openInputStream(uri)?.use { input ->
            val out = java.io.ByteArrayOutputStream()
            val chunk = ByteArray(64 * 1024)
            while (true) {
                val n = input.read(chunk)
                if (n < 0) break
                out.write(chunk, 0, n)
                if (out.size() > MAX_PROJECT_BYTES) return null
            }
            out.toString(Charsets.UTF_8.name())
        }
    } catch (_: Exception) { null }

    /**
     * Dosyayı okur ve native tarafa yükletir; YALNIZCA dosya geçerli bir proje ise
     * true döner (bkz. NativeLib.loadProject). Çağıran, false durumunda bu dosyayı
     * [currentProjectUri] YAPMAMALI — yoksa otomatik kayıt onun üzerine yazar.
     */
    fun loadFromUri(uri: Uri): Boolean {
        val data = readTextFromUri(uri) ?: return false
        return nativeLib.loadProject(data)
    }

    /**
     * Adsız çizimin otomatik kaydını (taslağı) geri yükler: açılış ekranındaki
     * "Kaydedilmemiş çizim" kartından ya da süreç arka planda öldürülmüşse.
     * [loadFromUri] ile aynı sözleşme: yalnızca geçerli veri yüklenir.
     */
    fun loadAutosave(): Boolean = try {
        val file = ProjectStore.draftFile(context)
        file.length() in 1..MAX_PROJECT_BYTES && nativeLib.loadProject(file.readText())
    } catch (_: Exception) { false }

    // Son yazılan taslak içeriği: periyodik kayıt değişmemiş taslağı her dakika yeniden
    // yazmasın (kayıtlı projede aynı işi isSceneDirty yapıyor).
    private var lastDraftData: String? = null

    /**
     * [quiet]: periyodik kayıtta yazma hatası her dakika uyarı göstermesin; kullanıcı
     * uyarıyı uygulamadan çıkarken (onPause, quiet=false) yine görür.
     */
    fun autoSave(quiet: Boolean = false) {
        val uri = currentProjectUri
        if (uri != null) {
            // Değişiklik yoksa kullanıcının dosyasına DOKUNMA. Eskiden her onPause'da
            // yazılıyordu: yalnızca açıp kapatmak bile dosyayı açılıştaki "Yeniden
            // Hesapla"nın sonucuyla değiştiriyordu (CNC dosyasında sessiz koordinat
            // farkı) ve salt-okunur sağlayıcılarda her çıkışta hata gösteriyordu.
            if (nativeLib.isSceneDirty()) saveToUri(uri, quiet)
        } else if (draftWritable) {
            // Önce geçici dosyaya, sonra atomik rename: süreç yazmanın ortasında
            // öldürülürse yarım bir autosave.json kalırdı — validate onu reddeder ve
            // geri yüklenecek çizim tamamen kaybolurdu. Böyle bir durumda en kötü
            // ihtimalle bir önceki tam kayıt kalır.
            try {
                val data = nativeLib.saveProject()
                // Boş sahne taslak değildir: yuvayı boşalt ki açılış ekranında boş bir
                // "kaydedilmemiş çizim" kartı görünmesin.
                if (ProjectStore.isEmptyScene(data)) {
                    ProjectStore.deleteDraft(context)
                    return
                }
                val target = ProjectStore.draftFile(context)
                if (data == lastDraftData && target.exists()) return
                val tmp = File(target.parentFile, target.name + ".tmp")
                tmp.writeText(data)
                if (tmp.renameTo(target)) lastDraftData = data else tmp.delete()
            } catch (_: Exception) {}
        }
    }

    // --- Takip listesi (tek kaynak: ProjectStore) ---

    fun getTrackedUris(): List<Uri> = ProjectStore.trackedUris(context)

    fun addTrackedUri(uri: Uri) = ProjectStore.add(context, uri)

    fun removeTrackedUri(uri: Uri) = ProjectStore.remove(context, uri)

    fun getUriDisplayName(uri: Uri?): String? = ProjectStore.displayName(context, uri)

    companion object {
        /** Proje dosyası üst sınırı. Gerçek çizimler bunun çok altında kalır. */
        const val MAX_PROJECT_BYTES = 16 * 1024 * 1024
    }
}
