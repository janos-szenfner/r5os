/*
 * SPDX-FileCopyrightText: 2026 R5OS Contributors
 * SPDX-License-Identifier: MIT
 */
#ifndef SLAAC_CLIENT_H
#define SLAAC_CLIENT_H


#include "AutoconfigClient.h"

#include <Locker.h>
#include <NetworkInterface.h>
#include <OS.h>
#include <netinet/in.h>


class DHCPv6Client;


class SLAACClient : public AutoconfigClient {
public:
								SLAACClient(BMessenger target,
									const char* device);
	virtual						~SLAACClient();

	virtual	status_t			Start();

			void				SetDHCPv6Client(DHCPv6Client* client);

private:
			struct PrefixRecord {
				in6_addr		prefix;
				in6_addr		address;
				bigtime_t		validUntil;
				uint8			length;
				bool			haveAddress;
				bool			onLink;
				bool			inUse;
			};

			struct RouterFlagsRecord {
				in6_addr		address;
				bigtime_t		validUntil;
				uint32			scope;
				bool			managed;
				bool			other;
				bool			inUse;
			};

	static	status_t			_Thread(void* data);
			status_t			_Run();
			status_t			_EnsureLinkLocal(BNetworkInterface& interface);
			status_t			_BindAndJoin(int socket, uint32 ifIndex);
			status_t			_SendSolicit(int socket, uint32 ifIndex);
			status_t			_ApplyAdvert(const uint8* buffer, ssize_t bytes,
									const sockaddr_in6& from, uint32 ifIndex);
			status_t			_ApplyDefaultRoute(const sockaddr_in6& from,
									uint32 ifIndex);
			void				_ApplyResolver(BMessage& resolver,
									int32 nameservers);
			void				_BuildSlaacAddress(const in6_addr& prefix,
									in6_addr& out) const;
			BString				_ToString(const in6_addr& address) const;
			bool				_Stopped() const;
			void				_Wake();
			void				_ExpirePrefixes();
			void				_ExpireRouterFlags();
			void				_UpdateRouterFlags(const sockaddr_in6& from,
									uint32 ifIndex, uint16 lifetime, bool managed,
									bool other);
			void				_PublishRouterFlags();
			void				_WithdrawPrefix(PrefixRecord& record);
			status_t			_ApplyPrefix(const in6_addr& prefix,
									uint8 length, uint8 flags, uint32 valid,
									uint32 ifIndex);
			void				_RemoveDefaultRoute(const char* why);

			thread_id			fThread;
			int					fSocket;
			int					fWakeRead;
			int					fWakeWrite;
			volatile int32		fStop;
			BLocker				fDHCPv6Lock;
			DHCPv6Client*		fDHCPv6Client;
			uint8				fMAC[6];
			bool				fHaveMAC;
			bool				fHaveDefaultRoute;
			sockaddr_in6		fDefaultGateway;
			bigtime_t			fRouterUntil;
				// when the router lifetime of fDefaultGateway ends
			PrefixRecord		fPrefixes[8];
			RouterFlagsRecord	fRouterFlags[8];
			int32				fPublishedRaFlags;
};


#endif	// SLAAC_CLIENT_H
