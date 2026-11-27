#ifndef WEB_ASSETS_H
#define WEB_ASSETS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const uint8_t *data;
    size_t length;
} web_asset_t;

void web_asset_index_html(web_asset_t *asset);
void web_asset_app_js(web_asset_t *asset);
void web_asset_style_css(web_asset_t *asset);

#ifdef __cplusplus
}
#endif

#endif
