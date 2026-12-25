/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __TCPCI_SC2150A_H
#define __TCPCI_SC2150A_H

struct i2c_client;
struct regmap;

#define SC2150A_VID	0x311c

int sc2150a_register_port(struct i2c_client *client, struct regmap *map);

#endif
