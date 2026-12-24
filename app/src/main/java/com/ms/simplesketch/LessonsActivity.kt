package com.ms.simplesketch

import android.content.Context
import android.content.Intent
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.os.Bundle
import android.view.Gravity
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import androidx.activity.addCallback
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.IntentCompat
import com.google.android.material.button.MaterialButton

/**
 * Bir araç grubunun alıştırma listesi. Alıştırma bunun ÜSTÜNDE açılır, bitince buraya dönülür. Çizim ekranından
 * gelindiyse o etkinlik kapanmıştır (native sahne süreçte tek); çıkışta EXTRA_TUTORIAL_RETURN ile yeniden açılır.
 */
class LessonsActivity : AppCompatActivity() {

    private val group by lazy { LessonGroup.valueOf(intent.getStringExtra(EXTRA_GROUP) ?: LessonGroup.CONSTRAINTS.name) }
    private val dp by lazy { resources.displayMetrics.density }
    private fun px(v: Int) = (v * dp).toInt()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_lessons)
        findViewById<TextView>(R.id.lessonsTitle).setText(group.title)
        findViewById<View>(R.id.btnBack).setOnClickListener { leave() }
        onBackPressedDispatcher.addCallback(this) { leave() }
    }

    override fun onResume() {
        super.onResume()
        val list = findViewById<LinearLayout>(R.id.lessonsList)
        list.removeAllViews()       // ✓'ler alıştırmadan dönünce yenilenir
        list.addView(TextView(this).apply {
            setText(if (group == LessonGroup.DRAWING && ViewSettings.fingerMode(context)) R.string.lessons_drawing_intro_aim else group.intro)
            textSize = 15f
            setLineSpacing(3 * dp, 1f)
            setTextColor(getColor(R.color.sketch_text))
            setPadding(px(16), px(14), px(16), px(14))
            background = GradientDrawable().apply { cornerRadius = 14 * dp; setColor(getColor(R.color.sketch_accent_dim)) }
        }, params(bottom = 14))
        val lessons = group.lessons
        val next = lessons.firstOrNull { !it.isLearned(this) }
        list.addView(MaterialButton(this, null, com.google.android.material.R.attr.materialButtonStyle).apply {
            text = getString(when (next) { lessons.first() -> R.string.lessons_start; null -> R.string.lessons_again; else -> R.string.lessons_continue })
            isAllCaps = false
            textSize = 16f
            minHeight = px(56)
            cornerRadius = px(14)
            setOnClickListener { open(next ?: lessons.first()) }
        }, params(bottom = 14))
        lessons.forEach { list.addView(row(it), params(bottom = 10)) }
    }

    private fun params(bottom: Int) = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
        .apply { bottomMargin = px(bottom) }

    private fun row(lesson: Lesson) = practiceRow(this, lesson.icon, lesson.title, getString(lesson.sub), lesson.isLearned(this)) { open(lesson) }

    private fun open(lesson: Lesson) = startActivity(lesson.intent(this))

    private fun leave() {
        IntentCompat.getParcelableExtra(intent, ProjectStore.EXTRA_TUTORIAL_RETURN, Intent::class.java)?.let { startActivity(it) }
        finish()
    }

    internal companion object {
        private const val EXTRA_GROUP = "lesson_group"
        fun intent(context: Context, group: LessonGroup) = Intent(context, LessonsActivity::class.java).putExtra(EXTRA_GROUP, group.name)
    }
}

/** Simge, başlık, açıklama ve (öğrenildiyse) ✓; [onClick] yoksa yalnız bilgi satırıdır. */
internal fun practiceRow(context: Context, icon: Int, title: Int, sub: String, learned: Boolean = false, onClick: (() -> Unit)? = null) = LinearLayout(context).apply {
    val dp = resources.displayMetrics.density
    fun px(v: Int) = (v * dp).toInt()
    gravity = Gravity.CENTER_VERTICAL
    setPadding(px(12), px(10), px(12), px(10))
    if (onClick != null) background = RippleDrawable(ColorStateList.valueOf(0x334DD0E1), GradientDrawable().apply {
        cornerRadius = 14 * dp
        setColor(context.getColor(R.color.sketch_surface))
        setStroke(px(1), context.getColor(R.color.sketch_outline))
    }, null)
    addView(ImageView(context).apply {
        setImageResource(icon)
        setColorFilter(context.getColor(R.color.sketch_text))
        setBackgroundResource(R.drawable.bg_icon_tile)
        setPadding(px(10), px(10), px(10), px(10))
    }, LinearLayout.LayoutParams(px(48), px(48)))
    addView(LinearLayout(context).apply {
        orientation = LinearLayout.VERTICAL
        setPadding(px(14), 0, px(8), 0)
        addView(TextView(context).apply {
            setText(title); textSize = 16f; setTypeface(typeface, Typeface.BOLD); setTextColor(context.getColor(R.color.sketch_text))
        })
        addView(TextView(context).apply { text = sub; textSize = 13f; setTextColor(context.getColor(R.color.sketch_text_muted)) })
    }, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
    if (learned) addView(ImageView(context).apply {
        setImageResource(R.drawable.ic_check)
        setColorFilter(context.getColor(R.color.sketch_success))
        contentDescription = context.getString(R.string.lessons_learned)
    }, LinearLayout.LayoutParams(px(24), px(24)))
    if (onClick != null) setOnClickListener { onClick() }
}
