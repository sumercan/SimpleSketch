package com.ms.simplesketch

import android.content.Context
import android.content.Intent

/**
 * Öğrenme yolunun bir durağı (1.3.0, kullanıcı isteği 2026-12-24: "tanıtım kartlarını tamamlatarak her şeyi öğretelim").
 * Sıra: üç rehber ([Guide]), sonra bütün araçlar ([Lesson]) panel panel. Biten kart "Sıradaki" ile öbürüne geçer; ✓'ler kalıcıdır.
 */
internal sealed interface Practice {
    val name: String
    val title: Int
    val sub: Int
    val icon: Int

    fun isLearned(context: Context) = name in learned(context)
    fun markLearned(context: Context) = prefs(context).edit().putStringSet(KEY, learned(context) + name).apply()

    fun intent(context: Context): Intent = Intent(context, MainActivity::class.java)
        .putExtra(ProjectStore.EXTRA_TUTORIAL, true).putExtra(ProjectStore.EXTRA_TUTORIAL_LESSON, name)

    companion object {
        val all: List<Practice> by lazy { Guide.entries + LessonGroup.entries.flatMap { it.lessons } }
        fun byName(name: String?) = all.firstOrNull { it.name == name } ?: Guide.FIRST
        fun after(practice: Practice) = all.getOrNull(all.indexOf(practice) + 1)
        fun firstUnlearned(context: Context) = learned(context).let { done -> all.firstOrNull { it.name !in done } }
        fun learnedCount(context: Context) = learned(context).let { done -> all.count { it.name in done } }

        private const val KEY = "lessons_learned"
        private fun prefs(context: Context) = context.getSharedPreferences("SimpleSketchPrefs", Context.MODE_PRIVATE)
        private fun learned(context: Context): Set<String> = prefs(context).getStringSet(KEY, null).orEmpty()
    }
}

/** Birden çok aracı birlikte anlatan rehberler. */
internal enum class Guide(override val title: Int, override val sub: Int, override val icon: Int) : Practice {
    FIRST(R.string.guide_first, R.string.help_learn_sub, R.drawable.ic_draw),
    TOOLS(R.string.help_tools, R.string.help_tools_sub, R.drawable.ic_view),
    SELECT(R.string.guide_select, R.string.guide_select_sub, R.drawable.ic_select)
}
