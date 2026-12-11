#
# Copyright (C) 2024 OpenWrt.org
#
# This is free software, licensed under the GNU General Public License v2.
# See /LICENSE for more information.
#

include $(TOPDIR)/rules.mk

PKG_NAME:=wifi-scripts
PKG_VERSION:=1.0
PKG_RELEASE:=6
PKG_LICENSE:=GPL-2.0

MTK_WIFI_FEED:=$(TOPDIR)/feeds/softmac_wifi_scripts
ifneq ($(wildcard $(MTK_WIFI_FEED)),)
PKG_FILE_DEPENDS:=$(wildcard $(MTK_WIFI_FEED)/*)
PKG_UNPACK=mkdir -p $(PKG_BUILD_DIR) && tar -C $(MTK_WIFI_FEED) --exclude=.git -cf - . | tar -C $(PKG_BUILD_DIR) -xf -
endif

PKG_MAINTAINER:=Felix Fietkau <nbd@nbd.name>
PKG_CONFIG_DEPENDS:=CONFIG_WIFI_SCRIPTS_UCODE

include $(INCLUDE_DIR)/package.mk

define Package/wifi-scripts
  SECTION:=utils
  CATEGORY:=Base system
  DEPENDS:=+netifd +ucode +ucode-mod-nl80211 +ucode-mod-rtnl +ucode-mod-ubus +ucode-mod-uci +ucode-mod-digest
  TITLE:=Wi-Fi configuration scripts
  PKGARCH:=all
endef

define Package/wifi-scripts/config
	source "$(SOURCE)/Config.in"
endef

define Package/wifi-scripts/description
 A set of scripts that handle setup and configuration of Wi-Fi devices.
endef

define Build/Configure
endef

define Build/Compile
endef

define Package/wifi-scripts/install
	$(INSTALL_DIR) $(1) $(1)/usr/share/hostap
	$(CP) $(PKG_BUILD_DIR)/files/* $(1)/
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/hostapd/hostapd.uc $(1)/usr/share/hostap/
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/hostapd/wpa_supplicant.uc $(1)/usr/share/hostap/
ifeq ($(CONFIG_WIFI_SCRIPTS_UCODE),y)
	$(CP) $(PKG_BUILD_DIR)/files-ucode/* $(1)/
endif
ifeq ($(CONFIG_WIFI_SCRIPTS_WPS_BUTTON_DISABLED),y)
	rm -f $(1)/etc/rc.button/wps
endif
endef

$(eval $(call BuildPackage,wifi-scripts))
