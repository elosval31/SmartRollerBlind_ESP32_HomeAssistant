#include "web_assets.h"

extern const uint8_t web_index_html_start[] asm("_binary_index_html_start");
extern const uint8_t web_index_html_end[] asm("_binary_index_html_end");
extern const uint8_t web_app_js_start[] asm("_binary_app_js_start");
extern const uint8_t web_app_js_end[] asm("_binary_app_js_end");
extern const uint8_t web_style_css_start[] asm("_binary_style_css_start");
extern const uint8_t web_style_css_end[] asm("_binary_style_css_end");

static void set_asset(web_asset_t *asset, const uint8_t *start, const uint8_t *end)
{
    if (asset == NULL) {
        return;
    }
    asset->data = start;
    asset->length = (size_t)(end - start);
}

void web_asset_index_html(web_asset_t *asset)
{
    set_asset(asset, web_index_html_start, web_index_html_end);
}

void web_asset_app_js(web_asset_t *asset)
{
    set_asset(asset, web_app_js_start, web_app_js_end);
}

void web_asset_style_css(web_asset_t *asset)
{
    set_asset(asset, web_style_css_start, web_style_css_end);
}
