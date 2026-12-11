package com.ms.simplesketch

import android.content.Intent
import android.net.Uri
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.view.inputmethod.EditorInfo
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.ImageButton
import android.widget.TextView
import android.widget.Toast
import androidx.activity.result.contract.ActivityResultContracts
import androidx.appcompat.app.AppCompatActivity
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.google.android.material.button.MaterialButton

class ProjectPickerActivity : AppCompatActivity() {

    private lateinit var projectListView: RecyclerView
    private lateinit var emptyState: View
    private lateinit var countLabel: TextView
    private lateinit var draftCard: com.google.android.material.card.MaterialCardView
    private val adapter = ProjectAdapter()

    private val openFileLauncher = registerForActivityResult(
        ActivityResultContracts.OpenDocument()
    ) { uri ->
        // Listeye ekleme ve kalıcı izin burada DEĞİL: dosya henüz doğrulanmadı.
        // Önceden burada ekleniyordu; yanlışlıkla seçilen bir fotoğraf "geçersiz"
        // uyarısına rağmen listede kalıyor, kartın "Sil"i de o fotoğrafı cihazdan
        // siliyordu. MainActivity dosya geçerliyse ekler (bkz. loadFromIntent).
        uri?.let { startDrawing(projectUri = it.toString(), trackOnSuccess = true) }
    }

    /** Klasör izni istenirken beklemeye alınan yeniden adlandırma isteği. */
    private data class PendingRename(val uri: Uri, val newFileName: String)

    private var pendingRename: PendingRename? = null

    private val treeLauncher = registerForActivityResult(
        ActivityResultContracts.OpenDocumentTree()
    ) { treeUri ->
        val pending = pendingRename
        pendingRename = null
        if (treeUri == null || pending == null) return@registerForActivityResult
        try {
            contentResolver.takePersistableUriPermission(
                treeUri,
                Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_GRANT_WRITE_URI_PERMISSION
            )
        } catch (_: Exception) { }

        val target = ProjectStore.treeDocumentUriFor(this, pending.uri)
        if (target == null) toast(getString(R.string.folder_access_wrong))
        else applyRename(pending.uri, target, pending.newFileName)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_project_picker)

        projectListView = findViewById(R.id.projectList)
        projectListView.layoutManager = LinearLayoutManager(this)
        projectListView.adapter = adapter

        emptyState = findViewById(R.id.emptyState)
        countLabel = findViewById(R.id.projectCount)

        findViewById<ImageButton>(R.id.btnHelp).setOnClickListener { showHelpDialog() }

        setupDraftCard()

        findViewById<MaterialButton>(R.id.btnNewDrawing).setOnClickListener { onNewDrawingClicked() }
        findViewById<MaterialButton>(R.id.btnOpenFromStorage).setOnClickListener {
            openFileLauncher.launch(arrayOf("application/json", "*/*"))
        }

        maybeShowHelpOnFirstLaunch()
    }

    // --- Rehber ---
    //
    // Çizim ekranının hamburger menüsündeydi, 2026-09-03'te buraya taşındı (kullanıcı
    // isteği): uygulamayı ilk açan kişinin gördüğü ekran burası. İlk açılışta bir kez
    // kendiliğinden gösterilir; sonra başlıktaki "?" düğmesiyle her zaman açılabilir.
    // Bayrak, ProjectStore'un kullandığı AYNI SharedPreferences dosyasında.

    private fun maybeShowHelpOnFirstLaunch() {
        val prefs = getSharedPreferences("SimpleSketchPrefs", MODE_PRIVATE)
        if (prefs.getBoolean("has_seen_onboarding", false)) return
        showHelpDialog()
        prefs.edit().putBoolean("has_seen_onboarding", true).apply()
    }

    private fun showHelpDialog() {
        SketchDialogs.builder(this)
            .setTitle(R.string.help_title)
            .setMessage(
                "SimpleSketch bir 2D CAD çizim uygulamasıdır.\n\n" +
                "BU EKRAN\n" +
                "• \"Yeni Çizim\" boş bir tuval açar, \"Dosyadan Aç\" cihazdaki bir " +
                ".json projesini ekler.\n" +
                "• Kaydetmeden çıktığınız çizim kaybolmaz: listenin üstünde " +
                "\"Kaydedilmemiş çizim\" kartı olarak bekler. Dokunarak kaldığınız yerden " +
                "devam eder, ☰ → Kaydet ile dosyaya dönüştürürsünüz.\n" +
                "• Kayıtlı bir projeye dokunarak açarsınız. Kartın sağındaki ⋮ (ya da " +
                "karta uzun basmak) yeniden adlandırma, listeden kaldırma ve silme " +
                "seçeneklerini gösterir.\n\n" +
                "ÇİZİM EKRANI\n" +
                "• Çizim: alt menüden bir şekil seçip ekrana dokunarak/sürükleyerek " +
                "çizersiniz.\n" +
                "• Seçim: bir şekle dokunup sürükleyerek taşırsınız; boş alana dokunup " +
                "sürüklemek görünümü kaydırır. İki parmakla yakınlaştırıp " +
                "uzaklaştırabilirsiniz.\n" +
                "• Kısıtlamalar: iki şekil arasına yatay/dikey/paralel/teğet gibi " +
                "ilişkiler, Boyutlar panelinden de uzunluk/yarıçap/açı gibi ölçüler " +
                "verebilirsiniz.\n" +
                "• Snap/Izgara/Ortho: Snap mevcut noktalara ve 45°'lik açılara yapışır, " +
                "Izgara bir kılavuz gösterip ona yapıştırır, Ortho çizimi yatay/dikeye " +
                "kilitler.\n" +
                "• Menü (☰): kaydetme, geri alma, \"Yeniden Hesapla\" ve çizimi ekrana " +
                "sığdırma komutları burada. Kayıtlı bir proje açılırken çizim zaten " +
                "kendiliğinden ekrana sığdırılır."
            )
            .setPositiveButton(R.string.help_ok, null)
            .show()
    }

    override fun onResume() {
        super.onResume()
        refreshProjectList()
        refreshDraftCard()
        // Önceki oturum beklenmedik kapandıysa (BugReport.onProcessStart saptadı) bir kez sor.
        BugReport.maybePromptAfterCrash(this)
    }

    // --- Kaydedilmemiş çizim (taslak) ---
    //
    // Taslak tek yuvadadır (bkz. ProjectStore.draftFile). Kart onu görünür yapar;
    // "Yeni Çizim" onu ezmeden önce sorar (kullanıcı isteği 2026-10-08).

    private fun setupDraftCard() {
        draftCard = findViewById(R.id.draftCard)
        draftCard.findViewById<TextView>(R.id.projectName).setText(R.string.draft_title)
        draftCard.findViewById<android.widget.ImageView>(R.id.projectIcon)
            .setImageResource(R.drawable.ic_draw)
        draftCard.strokeColor = getColor(R.color.sketch_accent)
        val menuButton = draftCard.findViewById<ImageButton>(R.id.btnMenu)
        menuButton.contentDescription = getString(R.string.draft_options)
        draftCard.setOnClickListener { resumeDraft() }
        draftCard.setOnLongClickListener { showDraftMenu(menuButton); true }
        menuButton.setOnClickListener { showDraftMenu(menuButton) }
    }

    private fun refreshDraftCard() {
        val modified = ProjectStore.draftModified(this)
        draftCard.visibility = if (modified == null) View.GONE else View.VISIBLE
        if (modified != null) {
            draftCard.findViewById<TextView>(R.id.projectMeta).text =
                getString(R.string.draft_meta, ProjectStore.formatDate(modified))
        }
    }

    private fun resumeDraft() {
        startActivity(Intent(this, MainActivity::class.java)
            .putExtra(ProjectStore.EXTRA_RESUME_DRAFT, true))
    }

    private fun onNewDrawingClicked() {
        if (ProjectStore.draftModified(this) == null) {
            startDrawing()
            return
        }
        SketchDialogs.builder(this)
            .setTitle(R.string.draft_pending_title)
            .setMessage(R.string.draft_pending_message)
            .setNegativeButton(R.string.action_cancel, null)
            .setNeutralButton(R.string.draft_discard_and_new) { _, _ ->
                ProjectStore.deleteDraft(this)
                startDrawing()
            }
            .setPositiveButton(R.string.draft_continue) { _, _ -> resumeDraft() }
            .show()
            .also { SketchDialogs.markDanger(it, android.content.DialogInterface.BUTTON_NEUTRAL) }
    }

    private fun showDraftMenu(anchor: View) {
        val menu = SketchDialogs.popupMenu(this, anchor)
        menu.menu.add(R.string.action_delete).setIcon(R.drawable.ic_trash)
        menu.setForceShowIcon(true)
        menu.setOnMenuItemClickListener { showDeleteDraftDialog(); true }
        menu.show()
    }

    private fun showDeleteDraftDialog() {
        SketchDialogs.builder(this)
            .setTitle(R.string.draft_delete_title)
            .setMessage(R.string.draft_delete_message)
            .setNegativeButton(R.string.action_cancel, null)
            .setPositiveButton(R.string.action_delete) { _, _ ->
                ProjectStore.deleteDraft(this)
                refreshDraftCard()
                toast(getString(R.string.draft_deleted))
            }
            .show()
            .also { SketchDialogs.markDanger(it, android.content.DialogInterface.BUTTON_POSITIVE) }
    }

    // Klasör seçici açıkken activity yeniden yaratılabilir; bekleyen istek kaybolmasın.
    override fun onSaveInstanceState(outState: Bundle) {
        super.onSaveInstanceState(outState)
        pendingRename?.let {
            outState.putString(STATE_PENDING_URI, it.uri.toString())
            outState.putString(STATE_PENDING_NAME, it.newFileName)
        }
    }

    override fun onRestoreInstanceState(savedInstanceState: Bundle) {
        super.onRestoreInstanceState(savedInstanceState)
        val uri = savedInstanceState.getString(STATE_PENDING_URI) ?: return
        val name = savedInstanceState.getString(STATE_PENDING_NAME) ?: return
        pendingRename = PendingRename(Uri.parse(uri), name)
    }

    private fun refreshProjectList() {
        val items = ProjectStore.trackedUris(this).map { ProjectStore.info(this, it) }
        adapter.submit(items)
        countLabel.text = items.size.toString()
        emptyState.visibility = if (items.isEmpty()) View.VISIBLE else View.GONE
        countLabel.visibility = if (items.isEmpty()) View.GONE else View.VISIBLE
    }

    private fun startDrawing(projectUri: String? = null, trackOnSuccess: Boolean = false) {
        val intent = Intent(this, MainActivity::class.java).apply {
            projectUri?.let { putExtra("project_uri", it) }
            if (trackOnSuccess) putExtra("track_project", true)
        }
        startActivity(intent)
    }

    // --- Proje işlemleri ---

    private fun onProjectClicked(info: ProjectStore.ProjectInfo) {
        if (!info.exists) {
            askRemoveMissing(info)
            return
        }
        startDrawing(info.accessUri.toString())
    }

    private fun showProjectMenu(anchor: View, info: ProjectStore.ProjectInfo) {
        val menu = SketchDialogs.popupMenu(this, anchor)
        menu.menuInflater.inflate(R.menu.menu_project_item, menu.menu)
        menu.setForceShowIcon(true)   // appcompat: her API'de ikonlar görünür
        menu.setOnMenuItemClickListener { item ->
            when (item.itemId) {
                R.id.action_rename -> { showRenameDialog(info); true }
                R.id.action_remove -> { removeFromList(info); true }
                R.id.action_delete -> { showDeleteDialog(info); true }
                else -> false
            }
        }
        menu.show()
    }

    private fun showRenameDialog(info: ProjectStore.ProjectInfo) {
        val input = EditText(this).apply {
            setText(info.displayName)
            setSelection(text.length)
            hint = getString(R.string.rename_hint)
            setSingleLine()
            imeOptions = EditorInfo.IME_ACTION_DONE
            SketchDialogs.styleEditText(this)
        }
        val pad = (20 * resources.displayMetrics.density).toInt()
        val container = FrameLayout(this).apply {
            setPadding(pad, pad / 2, pad, 0)
            addView(input)
        }

        SketchDialogs.builder(this)
            .setTitle(R.string.rename_title)
            .setView(container)
            .setNegativeButton(R.string.action_cancel, null)
            .setPositiveButton(R.string.action_save) { _, _ ->
                val raw = input.text.toString().trim()
                if (raw.isEmpty()) {
                    toast(getString(R.string.rename_empty))
                    return@setPositiveButton
                }
                doRename(info, ProjectStore.toFileName(raw))
            }
            .show()
    }

    private fun doRename(info: ProjectStore.ProjectInfo, newFileName: String) {
        if (newFileName == info.fileName) return
        // Klasör izni OLMADAN yeniden adlandırmak dosyaya erişimi kaybettirir
        // (bkz. ProjectStore.treeDocumentUriFor); o yüzden önce izni alıyoruz.
        val target = ProjectStore.treeDocumentUriFor(this, info.accessUri)
        when {
            target != null -> applyRename(info.uri, target, newFileName)
            // Kimlik değişmiyorsa klasör iznine gerek yok, doğrudan adlandır.
            !ProjectStore.renameChangesUri(info.accessUri) ->
                applyRename(info.uri, info.accessUri, newFileName)
            else -> askFolderAccess(info, newFileName)
        }
    }

    private fun applyRename(originalUri: Uri, targetUri: Uri, newFileName: String) {
        val newUri = ProjectStore.rename(this, targetUri, newFileName)
        if (newUri == null) {
            toast(getString(R.string.rename_failed))
            return
        }
        ProjectStore.replace(this, originalUri, newUri)
        refreshProjectList()
        // Dosya adı değişti ama erişim koptuysa bunu sessizce geçme: liste "Dosya
        // bulunamadı" gösterecek, kullanıcı nedenini bilsin.
        val renamed = ProjectStore.info(this, newUri)
        toast(getString(if (renamed.exists) R.string.rename_ok else R.string.rename_access_lost))
    }

    private fun askFolderAccess(info: ProjectStore.ProjectInfo, newFileName: String) {
        SketchDialogs.builder(this)
            .setTitle(R.string.folder_access_title)
            .setMessage(R.string.folder_access_message)
            .setNegativeButton(R.string.action_cancel, null)
            .setPositiveButton(R.string.folder_access_grant) { _, _ ->
                pendingRename = PendingRename(info.uri, newFileName)
                treeLauncher.launch(ProjectStore.parentFolderUri(info.accessUri))
            }
            .show()
    }

    private fun showDeleteDialog(info: ProjectStore.ProjectInfo) {
        // Proje olmayan bir dosya (2026-10-07 düzeltmesinden ÖNCE yanlışlıkla seçilip
        // listeye girmiş bir fotoğraf gibi) cihazdan SİLİNMEZ — yalnızca listeden
        // kaldırılabilir. Kullanıcının fotoğrafını "projeyi sil" diye yok etmeyelim.
        if (!info.fileName.endsWith(ProjectStore.EXTENSION, ignoreCase = true)) {
            SketchDialogs.builder(this)
                .setTitle(R.string.not_a_project_title)
                .setMessage(getString(R.string.not_a_project_message, info.fileName))
                .setNegativeButton(R.string.action_cancel, null)
                .setPositiveButton(R.string.action_remove_from_list) { _, _ -> removeFromList(info) }
                .show()
            return
        }
        SketchDialogs.builder(this)
            .setTitle(R.string.delete_title)
            .setMessage(getString(R.string.delete_message, info.displayName))
            .setNegativeButton(R.string.action_cancel, null)
            .setPositiveButton(R.string.action_delete) { _, _ ->
                val ok = ProjectStore.delete(this, info.accessUri)
                // Dosya silinemese bile (ör. artık yok) listeden düşür: liste ile
                // gerçeklik ayrışmasın.
                ProjectStore.remove(this, info.uri)
                refreshProjectList()
                toast(getString(if (ok) R.string.delete_ok else R.string.delete_failed))
            }
            .show()
            .also { SketchDialogs.markDanger(it, android.content.DialogInterface.BUTTON_POSITIVE) }
    }

    private fun removeFromList(info: ProjectStore.ProjectInfo) {
        ProjectStore.remove(this, info.uri)
        refreshProjectList()
        toast(getString(R.string.removed_from_list))
    }

    private fun askRemoveMissing(info: ProjectStore.ProjectInfo) {
        SketchDialogs.builder(this)
            .setTitle(R.string.file_missing)
            .setMessage(R.string.file_missing_open)
            .setNegativeButton(R.string.action_cancel, null)
            .setPositiveButton(R.string.action_remove_from_list) { _, _ -> removeFromList(info) }
            .show()
    }

    private fun toast(text: String) = Toast.makeText(this, text, Toast.LENGTH_SHORT).show()

    private companion object {
        const val STATE_PENDING_URI = "pending_rename_uri"
        const val STATE_PENDING_NAME = "pending_rename_name"
    }

    // --- Liste ---

    private inner class ProjectAdapter : RecyclerView.Adapter<ProjectAdapter.Holder>() {

        private val items = mutableListOf<ProjectStore.ProjectInfo>()

        fun submit(newItems: List<ProjectStore.ProjectInfo>) {
            items.clear()
            items.addAll(newItems)
            notifyDataSetChanged()
        }

        override fun getItemCount() = items.size

        override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): Holder {
            val v = LayoutInflater.from(parent.context)
                .inflate(R.layout.item_project, parent, false)
            return Holder(v)
        }

        override fun onBindViewHolder(holder: Holder, position: Int) = holder.bind(items[position])

        inner class Holder(view: View) : RecyclerView.ViewHolder(view) {
            private val name: TextView = view.findViewById(R.id.projectName)
            private val meta: TextView = view.findViewById(R.id.projectMeta)
            private val menuButton: ImageButton = view.findViewById(R.id.btnMenu)

            fun bind(info: ProjectStore.ProjectInfo) {
                name.text = info.displayName
                meta.text = ProjectStore.formatMeta(this@ProjectPickerActivity, info)
                meta.setTextColor(
                    getColor(if (info.exists) R.color.sketch_text_muted else R.color.sketch_danger)
                )
                itemView.alpha = if (info.exists) 1f else 0.6f
                itemView.setOnClickListener { onProjectClicked(info) }
                itemView.setOnLongClickListener { showProjectMenu(menuButton, info); true }
                menuButton.setOnClickListener { showProjectMenu(menuButton, info) }
            }
        }
    }
}
