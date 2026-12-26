package com.ms.simplesketch

import android.graphics.drawable.GradientDrawable
import android.os.Bundle
import android.text.SpannableStringBuilder
import android.text.Spanned
import android.text.style.ForegroundColorSpan
import android.text.style.RelativeSizeSpan
import android.view.Gravity
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.ScrollView
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.isVisible
import com.google.android.material.switchmaterial.SwitchMaterial

/** ☰ → Ayarlar. Yeni ayar: activity_settings.xml'e bir bölüm + burada kurulumu. Seçim anında saklanır, "Kaydet" yok. */
class SettingsActivity : AppCompatActivity() {

    private val tiles = mutableMapOf<CanvasBackground, ImageView>()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_settings)
        findViewById<View>(R.id.btnBack).setOnClickListener { finish() }

        val palette = findViewById<View>(R.id.backgroundPalette)
        findViewById<View>(R.id.rowBackground).setOnClickListener { row ->
            palette.isVisible = !palette.isVisible
            row.isSelected = palette.isVisible
            findViewById<View>(R.id.backgroundArrow).rotation = if (palette.isVisible) 180f else 0f
        }
        bindSwitch(R.id.rowRuler, R.id.switchRuler, ViewSettings.ruler(this)) { ViewSettings.setRuler(this, it) }
        bindSwitch(R.id.rowGrid, R.id.switchGrid, ViewSettings.grid(this)) { ViewSettings.setGrid(this, it) }

        bindChoice(R.id.rowDrawMode, R.id.drawModeName, R.string.settings_draw_mode,
            listOf(R.string.draw_mode_finger to R.string.draw_mode_finger_note, R.string.draw_mode_pen to R.string.draw_mode_pen_note),
            if (ViewSettings.fingerMode(this)) 0 else 1) { ViewSettings.setFingerMode(this, it == 0) }
        bindSwitch(R.id.rowSizeBar, R.id.switchSizeBar, ViewSettings.sizeBar(this)) { ViewSettings.setSizeBar(this, it) }
        val views = ConstraintView.entries - ConstraintView.CUSTOM
        bindChoice(R.id.rowConstraints, R.id.constraintsName, R.string.settings_constraints,
            views.map { it.nameRes to it.noteRes }, views.indexOf(ViewSettings.constraintView(this))) { ViewSettings.setConstraintView(this, views[it]) }

        val (light, dark) = CanvasBackground.entries.partition { it.isLight }
        addTiles(findViewById(R.id.darkBackgrounds), dark)
        addTiles(findViewById(R.id.lightBackgrounds), light)
        showSelected(CanvasBackground.current(this))
    }

    /** Satırın tamamı dokunulur; anahtarın kendisi yalnız durumu gösterir. */
    private fun bindSwitch(rowId: Int, switchId: Int, initial: Boolean, save: (Boolean) -> Unit) {
        val switch = findViewById<SwitchMaterial>(switchId)
        switch.isChecked = initial
        findViewById<View>(rowId).setOnClickListener { switch.toggle(); save(switch.isChecked) }
    }

    /** Satır seçili adı gösterir; dokununca seçenekler açıklamalarıyla açılır. */
    private fun bindChoice(rowId: Int, nameId: Int, title: Int, options: List<Pair<Int, Int>>, initial: Int, save: (Int) -> Unit) {
        val name = findViewById<TextView>(nameId)
        fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()
        var selected = initial.coerceAtLeast(0)
        name.setText(options[selected].first)
        findViewById<View>(rowId).setOnClickListener {
            // Hazır tek seçimli liste, çok satırlı açıklamayı kesiyor: pencere içeriği kadar açılsın diye kendi düğmelerimiz.
            val group = RadioGroup(this).apply { setPadding(dp(20), dp(8), dp(20), 0) }
            val dialog = SketchDialogs.builder(this).setTitle(title)
                .setView(ScrollView(this).apply { addView(group) })
                .setNegativeButton(R.string.action_cancel, null)
                .create()
            options.forEachIndexed { i, (head, note) ->
                group.addView(RadioButton(this).apply {
                    id = View.generateViewId()
                    text = SpannableStringBuilder(getString(head)).apply {
                        val from = length
                        append("\n").append(getString(note))
                        setSpan(RelativeSizeSpan(0.8f), from, length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                        setSpan(ForegroundColorSpan(getColor(R.color.sketch_text_muted)), from, length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                    }
                    textSize = 16f
                    setTextColor(getColor(R.color.sketch_text))
                    setPadding(dp(12), dp(8), 0, dp(8))
                    minHeight = dp(56)
                    isChecked = i == selected
                    setOnClickListener {
                        selected = i
                        save(i)
                        name.setText(head)
                        dialog.dismiss()
                    }
                }, RadioGroup.LayoutParams(RadioGroup.LayoutParams.MATCH_PARENT, RadioGroup.LayoutParams.WRAP_CONTENT))
            }
            dialog.show()
        }
    }

    private fun addTiles(container: LinearLayout, backgrounds: List<CanvasBackground>) {
        val dp = resources.displayMetrics.density
        for (rowItems in backgrounds.chunked(COLUMNS)) {
            val row = LinearLayout(this)
            for (background in rowItems) {
                val swatch = ImageView(this).apply { scaleType = ImageView.ScaleType.CENTER }
                tiles[background] = swatch
                val cell = LinearLayout(this).apply {
                    orientation = LinearLayout.VERTICAL
                    setPadding((4 * dp).toInt(), (4 * dp).toInt(), (4 * dp).toInt(), (8 * dp).toInt())
                    contentDescription = getString(background.nameRes)
                    addView(swatch, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, (56 * dp).toInt()))
                    addView(TextView(context).apply {
                        setText(background.nameRes)
                        textSize = 13f
                        gravity = Gravity.CENTER_HORIZONTAL
                        setTextColor(getColor(R.color.sketch_text))
                        setPadding(0, (6 * dp).toInt(), 0, 0)
                    }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))
                    setOnClickListener {
                        CanvasBackground.save(context, background)
                        showSelected(background)
                    }
                }
                row.addView(cell, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            }
            container.addView(row)
        }
    }

    private fun showSelected(selected: CanvasBackground) {
        val dp = resources.displayMetrics.density
        findViewById<TextView>(R.id.backgroundName).setText(selected.nameRes)
        findViewById<View>(R.id.backgroundSample).background = GradientDrawable().apply {
            cornerRadius = 8 * dp
            setColor(selected.color)
            setStroke(dp.toInt(), getColor(R.color.sketch_outline))
        }
        for ((background, swatch) in tiles) {
            val on = background == selected
            swatch.background = GradientDrawable().apply {
                cornerRadius = 12 * dp
                setColor(background.color)
                setStroke(((if (on) 3 else 1) * dp).toInt(), getColor(if (on) R.color.sketch_accent else R.color.sketch_outline))
            }
            swatch.setImageResource(if (on) R.drawable.ic_check else 0)
            swatch.setColorFilter(getColor(if (background.isLight) R.color.black else R.color.white))
            (swatch.parent as View).isSelected = on
        }
    }

    private companion object { const val COLUMNS = 3 }
}
