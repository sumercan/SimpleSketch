package com.ms.simplesketch

import android.content.Context
import android.content.Intent
import android.graphics.Typeface
import android.os.Bundle
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import androidx.activity.addCallback
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.IntentCompat
import androidx.core.content.edit
import androidx.core.view.isVisible
import com.google.android.material.button.MaterialButton
import com.google.android.material.progressindicator.LinearProgressIndicator

/**
 * İlk açılış ekranı: bu sürümde neler değişti + öğrenme yolu ([Practice]). Yeni kurulumda önce yol, güncellemede önce yenilikler.
 * Sonra "?" / ☰ → Yardım → Yenilikler'den (önce yenilikler) ve açılış ekranındaki "Öğrenmeye devam et" kartından (önce yol) açılır.
 *
 * YENİ SÜRÜMDE: [NEWS]'i ve [NEWS_VERSION_NAME]'i değiştir, [NEWS_VERSION]'ı artır. Anlatacak bir şey yoksa dokunma:
 * ekran yalnız [NEWS_VERSION] büyüyünce yeniden çıkar.
 */
class WelcomeActivity : AppCompatActivity() {

    private val first by lazy { intent.getBooleanExtra(EXTRA_FIRST, false) }
    /** Üstte yenilikler mi (güncelleme, Yardım → Yenilikler), öğrenme yolu mu (yeni kurulum, "Öğrenmeye devam et" kartı)? */
    private val newsFirst by lazy { if (first) isUpdate(this) else intent.getBooleanExtra(EXTRA_NEWS, false) }
    private val dp by lazy { resources.displayMetrics.density }
    private fun px(v: Int) = (v * dp).toInt()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_welcome)
        findViewById<View>(R.id.btnBack).setOnClickListener { leave() }
        findViewById<View>(R.id.btnLanguage).setOnClickListener { AppLanguage.showPicker(this) }
        findViewById<View>(R.id.btnLater).setOnClickListener { leave() }
        onBackPressedDispatcher.addCallback(this) { leave() }
    }

    override fun onResume() {
        super.onResume()        // ✓'ler alıştırmadan dönünce yenilenir
        val locked = first && mustFinish(this)
        findViewById<TextView>(R.id.welcomeTitle).text = when {
            newsFirst -> getString(R.string.welcome_title_update, NEWS_VERSION_NAME)
            first -> getString(R.string.welcome_title_new)
            else -> getString(R.string.learn_card_title)
        }
        findViewById<View>(R.id.btnBack).isVisible = !first
        findViewById<View>(R.id.btnLanguage).isVisible = first
        findViewById<View>(R.id.btnLater).isVisible = first && !locked

        val list = findViewById<LinearLayout>(R.id.welcomeList)
        list.removeAllViews()
        if (locked) list.addView(text(getString(R.string.welcome_required), 15f, R.color.sketch_text), params(0, 10))
        if (newsFirst) { addNews(list); addPath(list) } else { addPath(list); addNews(list) }

        val next = if (locked) Guide.entries.first { !it.isLearned(this) } else Practice.firstUnlearned(this)
        val done = Practice.learnedCount(this)
        findViewById<LinearProgressIndicator>(R.id.welcomeProgress).apply { max = Practice.all.size; progress = done }
        findViewById<TextView>(R.id.welcomeProgressText).text = progressText(this)
        findViewById<MaterialButton>(R.id.btnLearn).apply {
            setText(when { next == null -> R.string.lessons_again; done == 0 -> R.string.welcome_start; else -> R.string.lessons_continue })
            setOnClickListener { open((next ?: Guide.FIRST).intent(context)) }
        }
    }

    private fun addNews(list: LinearLayout) {
        if (!newsFirst) list.addView(heading(R.string.welcome_news), params(6, 10))      // başlık zaten bunu söylüyor
        for ((icon, title, sub) in NEWS) list.addView(practiceRow(this, icon, title, getString(sub)), params(0, 8))
    }

    private fun addPath(list: LinearLayout) {
        list.addView(heading(R.string.welcome_path), params(6, 4))
        if (!(first && mustFinish(this))) list.addView(text(getString(R.string.welcome_path_note), 14f, R.color.sketch_text_muted), params(0, 10))
        for (guide in Guide.entries)
            list.addView(practiceRow(this, guide.icon, guide.title, getString(guide.sub), guide.isLearned(this)) { open(guide.intent(this)) }, params(0, 8))
        for (group in LessonGroup.entries) {
            val done = group.lessons.count { it.isLearned(this) }
            list.addView(practiceRow(this, group.icon, group.title, getString(R.string.welcome_group_sub, getString(group.sub), done, group.lessons.size),
                done == group.lessons.size) { open(LessonsActivity.intent(this, group)) }, params(0, 8))
        }
    }

    private fun heading(res: Int) = text(getString(res), 18f, R.color.sketch_accent).apply {
        setTypeface(typeface, Typeface.BOLD)
        androidx.core.view.ViewCompat.setAccessibilityHeading(this, true)
    }

    private fun text(value: String, size: Float, color: Int) = TextView(this).apply {
        text = value; textSize = size; setTextColor(getColor(color)); setLineSpacing(2 * dp, 1f)
    }

    private fun params(top: Int, bottom: Int) = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
        .apply { topMargin = px(top); bottomMargin = px(bottom) }

    /** Alıştırma bunun üstünde açılır, bitince buraya dönülür. */
    private fun open(practice: Intent) { markSeen(this); startActivity(practice) }

    private fun leave() {
        if (first && mustFinish(this)) { finishAffinity(); return }
        markSeen(this)          // gösterince değil: süreç bu arada ölürse ekran kaybolmasın
        IntentCompat.getParcelableExtra(intent, ProjectStore.EXTRA_TUTORIAL_RETURN, Intent::class.java)?.let { startActivity(it) }
        finish()
    }

    internal companion object {
        /** true: ilk açılışta üç rehber ([Guide]) bitmeden çizime geçilmez. */
        private const val REQUIRE_GUIDES = true

        private const val NEWS_VERSION = 6
        private const val NEWS_VERSION_NAME = "1.3.1"
        private val NEWS = listOf(
            Triple(R.drawable.ic_length, R.string.settings_size_bar, R.string.news_size_bar_sub),
            Triple(R.drawable.ic_add, R.string.news_cross, R.string.news_cross_sub),
            Triple(R.drawable.ic_select, R.string.news_select, R.string.news_select_sub),
            Triple(R.drawable.ic_move, R.string.news_move, R.string.news_move_sub),
            Triple(R.drawable.ic_constraints_auto, R.string.news_auto, R.string.news_auto_sub),
            Triple(R.drawable.ic_draw, R.string.news_lessons, R.string.news_lessons_sub),
            Triple(R.drawable.ic_settings, R.string.news_settings, R.string.news_settings_sub),
            Triple(R.drawable.ic_tangent, R.string.news_solver, R.string.news_solver_sub),
            Triple(R.drawable.ic_battery, R.string.news_battery, R.string.news_battery_sub))

        private const val EXTRA_FIRST = "welcome_first"
        private const val EXTRA_NEWS = "welcome_news"
        private const val KEY_SEEN = "whats_new_seen"
        private const val KEY_CARD_HIDDEN = "learn_card_hidden"
        /** 1.2.x'in ilk açılış önerisi: varsa bu bir güncellemedir. */
        private const val KEY_OLD_OFFER = "has_seen_tutorial_offer"

        private fun prefs(context: Context) = context.getSharedPreferences("SimpleSketchPrefs", Context.MODE_PRIVATE)
        private fun seen(context: Context) = prefs(context).getInt(KEY_SEEN, 0) >= NEWS_VERSION
        private fun markSeen(context: Context) = prefs(context).edit { putInt(KEY_SEEN, NEWS_VERSION) }
        fun mustFinish(context: Context) = REQUIRE_GUIDES && Guide.entries.any { !it.isLearned(context) }

        /** Yedekten dönen telefonda paket yeni kurulmuştur ama ayarlar eskidir: o da güncelleme sayılır. */
        private fun isUpdate(context: Context) = prefs(context).contains(KEY_OLD_OFFER) ||
            context.packageManager.getPackageInfo(context.packageName, 0).let { it.firstInstallTime != it.lastUpdateTime }

        fun isDue(context: Context) = !seen(context) || mustFinish(context)
        fun firstOpen(context: Context) = Intent(context, WelcomeActivity::class.java).putExtra(EXTRA_FIRST, true)
        fun news(context: Context) = Intent(context, WelcomeActivity::class.java).putExtra(EXTRA_NEWS, true)
        fun showsCard(context: Context) = seen(context) && prefs(context).getInt(KEY_CARD_HIDDEN, 0) < NEWS_VERSION && Practice.firstUnlearned(context) != null
        fun hideCard(context: Context) = prefs(context).edit { putInt(KEY_CARD_HIDDEN, NEWS_VERSION) }
        fun progressText(context: Context): String = context.getString(R.string.learn_progress, Practice.learnedCount(context), Practice.all.size)
    }
}
