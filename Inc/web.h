// web.h - the built-in web pages on port 80 (see web.c)
#ifndef WEB_H
#define WEB_H

#include <stdint.h>

// Handle one received TCP frame: answers the browser with the
// status page, the settings form, or the result of saving.
void web_handle_tcp(const uint8_t *f, uint32_t len);

#endif
