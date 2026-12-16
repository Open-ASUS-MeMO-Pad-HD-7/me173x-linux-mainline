#ifndef ME173X_LK_PRINT_H
#define ME173X_LK_PRINT_H

/* LK debug prints stay silent: this driver's own output channel is the
 * USB stream it provides, and kernel printk is its input.
 */
#define print(...)   do { } while (0)
#define printf(...)  do { } while (0)

#endif /* ME173X_LK_PRINT_H */
