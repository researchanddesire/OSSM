#pragma once

// The page a phone gets after Save on the Wi-Fi setup page, kept free of
// Arduino so the native tests can check it (test/test_setup_portal). The
// remote's setup page answers with the same one.

namespace setup_portal {

// A network is called whatever its owner typed: its name must not become a
// part of the page.
template <typename Text>
void addEscaped(Text &page, const char *text) {
    for (const char *c = text; *c != '\0'; ++c) {
        switch (*c) {
            case '&':
                page += "&amp;";
                break;
            case '<':
                page += "&lt;";
                break;
            case '>':
                page += "&gt;";
                break;
            case '"':
                page += "&quot;";
                break;
            case '\'':
                page += "&#39;";
                break;
            default:
                page += *c;
        }
    }
}

// What the page says, in the words of the OSSM's own screen.
struct Reply {
    const char *title;
    const char *text;
    // The network that the OSSM tries at the moment, else empty. The phone
    // then asks every three seconds how it went.
    const char *joining = "";
};

template <typename Text>
void addReplyPage(Text &page, const Reply &reply) {
    const bool waits = reply.joining[0] != '\0';
    page +=
        "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
        "<meta name=\"viewport\" content=\"width=device-width,"
        "initial-scale=1\"><title>OSSM Setup</title>";
    if (waits) {
        page += "<meta http-equiv=\"refresh\" content=\"3;url=/wifisave\">";
    }
    page +=
        "<style>body{max-width:500px;margin:0 auto;padding:1em;"
        "font-family:verdana,sans-serif;text-align:center}"
        "a{display:block;margin-top:2em;padding:.8em;border-radius:.3em;"
        "background:#1fa3ec;color:#fff;text-decoration:none}</style></head>"
        "<body><h2>";
    page += reply.title;
    page += "</h2><p>";
    if (waits) {
        page += "The OSSM is joining <b>";
        addEscaped(page, reply.joining);
        page += "</b>. ";
    }
    page += reply.text;
    if (waits) page += " OSSM Setup closes once it is connected.";
    page += "</p><a href=\"/wifi\">Choose the network again</a></body></html>";
}

}  // namespace setup_portal
