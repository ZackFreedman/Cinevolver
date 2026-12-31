SET(SOURCES components/ui_comp_arcbuttonarray.c
    components/ui_comp.c
    screens/ui_Screen4.c
    ui_theme_manager.c
    ui_themes.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    images/ui_img_noun_arrow_3134107__512__custom____copy_png.c
    images/ui_img_noun_arrow_3134107__512__custom__png.c
    images/ui_img_noun_footage_6886423__512__custom__png.c
    images/ui_img_noun_effect_5100993__512__custom__png.c
    images/ui_img_noun_blinktransition_5894291__512__custom__png.c
    images/ui_img_noun_cutimage_4296833__512__custom__png.c
    images/ui_img_noun_rendering_8119483__512__custom__png.c
    images/ui_img_noun_audio_8354097__512__custom__png.c
    images/ui_img_noun_mediabookmark_5100794__512__custom__png.c
    images/ui_img_noun_down_2611422__512__custom__png.c)

add_library(ui ${SOURCES})
