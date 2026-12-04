/*
 * Copyright 2006-2015, Haiku, Inc. All Rights Reserved.
 * Distributed under the terms of the MIT License.
 *
 * Authors:
 *		Axel Dörfler, axeld@pinc-software.de
 */
#ifndef _NET_SERVER_H
#define _NET_SERVER_H


#define kNetServerSignature		"application/x-vnd.haiku-net_server"

#define kMsgConfigureInterface		'COif'
#define kMsgAutoConfigureFailed		'COaf'
#define kMsgConfigureResolver		'COrs'
#define kMsgCountPersistentNetworks	'CPnw'
#define kMsgGetPersistentNetwork	'GPnw'
#define kMsgAddPersistentNetwork	'APnw'
#define kMsgRemovePersistentNetwork	'RPnw'
#define kMsgJoinNetwork				'JNnw'
#define kMsgLeaveNetwork			'LVnw'
#define kMsgAutoJoinNetwork			'AJnw'
#define kMsgIsServiceRunning		'IRsv'

/*
	R5OS modifications in this file are MIT, like the original work. They are
	wrapped in SPDX-Snippet markers. The copyright and license notice above
	still cover the original work.
*/

// SPDX-SnippetBegin
// SPDX-SnippetCopyrightText: 2026 R5 Operating System Contributors
// SPDX-License-Identifier: MIT
#define kResolverFieldSource		"resolver_source"
#define kResolverFieldActive		"resolver_active"

#define kResolverSourceDHCPv4		"dhcp4"
#define kResolverSourceSLAAC		"slaac"
#define kResolverSourceDHCPv6		"dhcpv6"
// SPDX-SnippetEnd


#endif	// _NET_SERVER_H
