#pragma once
#include <stdbool.h>

/* Sentry logic (sentry.c). app_main.c connects it to RainMaker. */

typedef struct {
    int   level;        /* 0 clear, 1 warning, 2 alert, 3 critical */
    int   dist;         /* cm, 999 = no echo */
    int   angle;        /* servo angle in degrees */
    bool  armed;
    float temp;         /* temperature shown (real or injected) */
    bool  temp_valid;
    bool  temp_alarm;
} sentry_status_t;

void sentry_start(void);                      /* starts all sentry tasks; works without Wi-Fi */
void sentry_get_status(sentry_status_t *st);
void sentry_set_armed(bool armed);
void sentry_set_mute(bool mute);
void sentry_set_warn_cm(int cm);
void sentry_set_alert_cm(int cm);

/* Called by the sentry when a push notification is due. sentry.c has a weak version that
 * prints [NOTIFY-SIM]; app_main.c overrides it to send a RainMaker alert. */
void sentry_notify(const char *msg);
