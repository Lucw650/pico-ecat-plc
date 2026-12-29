/*
 * ecat_alias.h - find slaves by their Alias ID.
 *
 * The user sets an Alias ID on every drive (1..255). After ecat_scan,
 * ecat_read_aliases() reads that value from every slave. The application then
 * looks up a drive with ecat_find_alias(), independent of its position
 * in the cable.
 *
 * Where the alias is stored depends on the manufacturer. Order per slave:
 *   1. vendor/product is in the source table -> read that CoE object;
 *   2. otherwise (or the object gave 0) -> ESC register 0x0012
 *      (configured station alias, loaded from the EEPROM);
 *   3. both 0 -> no alias.
 * Built in: STEPPERONLINE A6N (vendor 0x00400000, product 0x715): 0x2013:02.
 *
 * Checks (ecat_read_aliases):
 *   - a CiA402 drive (0x1000 bits 0-15 = 402) with alias > 255 -> ECAT_ERR_ALIAS_RANGE
 *   - the same alias on two slaves                           -> ECAT_ERR_ALIAS_DUP
 *   In both cases the slaves involved are in m->alias_err_slave[].
 *   Alias 0 is no error: that slave just cannot be found through an
 *   alias. There is never a fallback to the position in the cable.
 *
 * The library never writes the alias.
 */
#ifndef ECAT_ALIAS_H
#define ECAT_ALIAS_H

#include <stdint.h>
#include "ecat_master.h"

#define ECAT_ALIAS_SRC_NONE  0
#define ECAT_ALIAS_SRC_SDO   1      /* manufacturer object via CoE    */
#define ECAT_ALIAS_SRC_REG   2      /* ESC register 0x0012            */

#define ECAT_ALIAS_MAX       255    /* highest valid Alias ID         */

#ifndef ECAT_ALIAS_USER_SOURCES
#define ECAT_ALIAS_USER_SOURCES 4   /* extra sources via ecat_alias_source_add */
#endif

/* Add an extra source for another drive type (before ecat_read_aliases).
 * product 0 = every product of this vendor. Return ECAT_OK or ECAT_ERR_SIZE. */
int ecat_alias_source_add(uint32_t vendor, uint32_t product, uint16_t index, uint8_t sub);

/* Read the alias and device type (0x1000) of all slaves. In PREOP, blocking.
 * Return: number of slaves with an alias, or <0 (see the checks above). */
int ecat_read_aliases(ecat_master_t *m);

/* Slave index with this alias, or ECAT_ERR_NOTFOUND. Reads the aliases
 * itself first if that has not been done yet. */
int ecat_find_alias(ecat_master_t *m, uint16_t alias);

/* Alias of a CiA402 drive, for use after ecat_read_aliases (whatever that returned):
 * 1..255, 0 = none set, ECAT_ERR_ALIAS_DUP = another drive has the same one,
 * ECAT_ERR_ALIAS_RANGE = some drive has one > 255 (then no alias can be trusted).
 * Unlike ecat_read_aliases an equal alias of an I/O module is no error here. */
int ecat_drive_alias(const ecat_master_t *m, int slave);

const char *ecat_alias_src_str(uint8_t src);

#endif
