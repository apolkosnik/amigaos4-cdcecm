/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Copyright (C) 2026 Adam Polkosnik */
/*
 * cdcecm.device - SANA-II driver for USB Ethernet adapters that speak the
 * standard CDC-ECM protocol (USB class 02/06), for AmigaOS 4.1.
 *
 * Many adapters offer ECM as a second USB configuration next to their own
 * vendor protocol (Realtek RTL8152/8153, for one); others offer only ECM.
 * The driver looks for a configuration with an ECM control interface,
 * selects it, switches the data interface to its alternate setting with the
 * bulk endpoints, and moves one Ethernet frame per bulk transfer. Link
 * state and speed come from the control interface's interrupt endpoint.
 * The MAC address is the iMACAddress string of the ECM descriptor.
 *
 * The SANA-II side is the same as gmac.device's and ax88179.device's.
 * The adapter is claimed when the unit is opened, and claimed again when it
 * is plugged back in after being pulled.
 *
 * Environment variables (all optional, read when the unit starts):
 *   ECM_DEBUG=1                write a log (RAM:cdcecm.log unless ECM_LOG)
 *   ECM_LOG=<file>             log file
 *   ECM_MAC=xx:xx:xx:xx:xx:xx  station address to use
 *   ECM_DEVICE=vvvv:pppp       use only this adapter (hex vendor:product)
 */

#include <exec/exec.h>
#include <exec/devices.h>
#include <exec/errors.h>
#include <exec/resident.h>
#include <exec/interfaces.h>
#include <exec/emulation.h>
#include <devices/sana2.h>
#include <devices/newstyle.h>
#include <devices/timer.h>
#include <dos/dos.h>
#include <dos/dostags.h>
#include <dos/var.h>
#include <usb/usb.h>
#include <usb/system.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/usbsys.h>

#include <stddef.h>

#define DEVNAME   "cdcecm.device"
#define VERSION   0
#define REVISION  2
#define VSTRING   "cdcecm.device 0.2 (30.12.2026)"

#define ETH_HLEN       14
#define ETH_MTU        1500
#define ETH_MAXFRAME   (ETH_HLEN + ETH_MTU)
#define ETH_MINFRAME   60

#define NRX            4              /* bulk IN transfers kept in flight */
#define RX_BUF         2048           /* one frame per transfer */
#define NTX            8              /* bulk OUT transfers */
#define TX_BUF         (ETH_MAXFRAME + 8)
#define INT_BUF        64

/* CDC */
#define USB_CLASS_COMM                      0x02
#define USB_CLASS_CDC_DATA                  0x0a
#define USB_CDC_SUBCLASS_ETHERNET           0x06
#define USB_DT_CS_INTERFACE                 0x24
#define USB_CDC_UNION_TYPE                  0x06
#define USB_CDC_ETHERNET_TYPE               0x0f
#define USB_CDC_SET_ETHERNET_PACKET_FILTER  0x43
#define   PACKET_TYPE_PROMISCUOUS           0x01
#define   PACKET_TYPE_ALL_MULTICAST         0x02
#define   PACKET_TYPE_DIRECTED              0x04
#define   PACKET_TYPE_BROADCAST             0x08
#define USB_CDC_NOTIFY_NETWORK_CONNECTION   0x00
#define USB_CDC_NOTIFY_SPEED_CHANGE         0x2a

int32 _start(void) { return -1; }

/* ---------------------------------------------------------------------- */

struct Opener
{
    struct MinNode node;
    struct MinList read_list;
    struct MinList orphan_list;
    struct MinList event_list;
    APTR rx_copy;
    APTR tx_copy;
    struct Hook *hook;            /* S2_SANA2HOOK: native code, or NULL */
    BOOL hook_rx, hook_tx;        /* the methods it knows */
    BOOL prom;
};

struct EUnit
{
    struct Unit u;
    struct SignalSemaphore lock;
    struct MinList openers;
    struct MinList pending_writes;

    struct Task *task;
    struct MsgPort *port;          /* SANA-II requests */
    struct Task *parent;
    int8 parent_sig;
    BOOL init_ok;
    volatile BOOL stop;

    /* USB */
    struct MsgPort *usbport;       /* usbsys.device open/control requests */
    struct MsgPort *ioport;        /* bulk/interrupt transfer replies */
    struct MsgPort *notport;       /* detach notifications */
    struct IORequest *usbreq;
    BOOL usb_open;
    struct UsbRawFunction *rawfkt;
    struct UsbFunction *fkt;
    struct UsbInterface *ctl_ifc, *data_ifc;
    struct UsbEndPoint *ep0, *ep_in, *ep_out, *ep_int;
    uint32 out_maxpkt;
    uint8 ctl_ifnum;
    BOOL attached;
    uint16 vid, pid;
    uint16 want_vid, want_pid;     /* ECM_DEVICE */

    struct USBIOReq *rxreq[NRX];
    uint8 *rxbuf[NRX];
    BOOL rx_busy[NRX];
    uint32 rx_errors_row, tx_errors;

    struct USBIOReq *txreq[NTX];
    uint8 *txbuf[NTX];
    BOOL tx_busy[NTX];

    struct USBIOReq *intreq;
    uint8 *intbuf;
    BOOL int_busy;

    /* timer */
    struct MsgPort *tport;
    struct TimeRequest *treq;
    BOOL timer_open, timer_busy;

    /* state */
    uint8 dev_addr[6], cur_addr[6];
    BOOL have_addr;
    BOOL configured, online, link_up, full_duplex;
    uint32 speed;
    uint32 mcast_count;
    uint16 filter;
    struct Sana2DeviceStats stats;
};

struct EBase
{
    struct Device dev;
    BPTR seglist;
    struct SignalSemaphore lock;
    struct EUnit *unit;
};

struct ExecIFace *IExec;
struct DOSIFace *IDOS;
struct USBSysIFace *IUSBSys;
struct Library *DOSBase;
static struct EBase *gbase;
static struct EUnit *gunit;
static BPTR logfh;
static BOOL dbg;
static uint32 dbg_left = 200;     /* detailed RX/TX lines still to log */

/* ---------------------------------------------------------------------- */
/* Small helpers (no C library)                                           */

void *memset(void *d, int c, size_t n)
{
    uint8 *p = d;
    while (n--) *p++ = (uint8)c;
    return d;
}

void *memcpy(void *d, const void *s, size_t n)
{
    uint8 *p = d;
    const uint8 *q = s;
    while (n--) *p++ = *q++;
    return d;
}

static void new_list(struct MinList *l)
{
    l->mlh_Head = (struct MinNode *)&l->mlh_Tail;
    l->mlh_Tail = NULL;
    l->mlh_TailPred = (struct MinNode *)&l->mlh_Head;
}

#define LIST_EMPTY(l)  ((l)->mlh_TailPred == (struct MinNode *)(l))
#define FOR_LIST(l, n, nx) for ((n) = (APTR)(l)->mlh_Head; ((nx) = (APTR)((struct MinNode *)(n))->mln_Succ); (n) = (nx))

/* Log file only (ECM_DEBUG): no DebugPrintF, which on the Mac mini goes out
   of the built-in Ethernet and, with older kernel patches, stalls gmac.device */
#define LOG(fmt, ...) do { \
    if (logfh) { IDOS->FPrintf(logfh, fmt, ##__VA_ARGS__); IDOS->FFlush(logfh); } \
} while (0)

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static BOOL parse_mac(const char *s, uint8 *mac)
{
    int i;
    for (i = 0; i < 6; i++)
    {
        int h = hexval(s[0]), l = hexval(s[1]);
        if (h < 0 || l < 0) return FALSE;
        mac[i] = (uint8)(h << 4 | l);
        s += 2;
        if (i < 5) { if (*s != ':' && *s != '-') return FALSE; s++; }
    }
    return TRUE;
}

static BOOL get_env(const char *name, char *buf, int32 size)
{
    return IDOS && IDOS->GetVar(name, buf, size, GVF_GLOBAL_ONLY) > 0;
}

static BOOL addr_is_zero(const uint8 *a)
{
    return !(a[0] | a[1] | a[2] | a[3] | a[4] | a[5]);
}

static uint32 le32(const uint8 *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32)p[3] << 24; }

/* ---------------------------------------------------------------------- */
/* ECM control                                                            */

static void apply_filter(struct EUnit *u)
{
    struct Opener *o, *nx;
    BOOL prom = FALSE;
    LONG err;
    if (!u->attached) return;
    FOR_LIST(&u->openers, o, nx) if (o->prom) prom = TRUE;
    u->filter = 0;
    if (u->online)
    {
        u->filter = PACKET_TYPE_DIRECTED | PACKET_TYPE_BROADCAST;
        if (u->mcast_count) u->filter |= PACKET_TYPE_ALL_MULTICAST;
        if (prom) u->filter |= PACKET_TYPE_PROMISCUOUS;
    }
    err = IUSBSys->USBEPControlXfer(u->usbreq, u->ep0, USB_CDC_SET_ETHERNET_PACKET_FILTER,
              USBSDT_DIR_HOSTTODEV | USBSDT_TYP_CLASS | USBSDT_REC_INTERFACE,
              u->filter, u->ctl_ifnum, NULL, 0, TAG_DONE);
    /* optional request: some devices stall it and filter by themselves */
    if (err && err != USBERR_STALL)
        LOG("packet filter %04lx failed (%ld)\n", (ULONG)u->filter, err);
}

/* the MAC address string: 12 hex digits, UTF-16 */
static BOOL read_mac(struct EUnit *u, uint8 idx, uint8 *mac)
{
    struct USBBusDscHead *s;
    int i;
    BOOL ok = FALSE;
    if (!idx) return FALSE;
    s = IUSBSys->USBEPGetDescriptor(u->usbreq, u->ep0, USBSDT_TYP_STANDARD | USBSDT_REC_DEVICE,
                                    USBDESC_STRING, idx, TAG_DONE);
    if (!s) return FALSE;
    if (s->dh_Length >= 2 + 24)
    {
        const uint8 *c = (const uint8 *)s + 2;
        ok = TRUE;
        for (i = 0; i < 6 && ok; i++)
        {
            int h = hexval(c[4 * i]), l = hexval(c[4 * i + 2]);
            if (h < 0 || l < 0) ok = FALSE;
            else mac[i] = (uint8)(h << 4 | l);
        }
    }
    IUSBSys->USBFreeDescriptors(s);
    return ok;
}

/* ---------------------------------------------------------------------- */
/* USB attach / detach                                                    */

static void usb_release(struct EUnit *u);

/* where the ECM pieces are in one configuration */
struct ecm_layout
{
    uint8 ctl, data, data_alt, mac_idx;
    uint8 in_addr, out_addr, int_addr;
    uint32 out_maxpkt;
};

static BOOL find_ecm(struct USBBusCfgDsc *cfg, struct ecm_layout *l)
{
    struct USBBusDscHead *d;
    int cur_if = -1, cur_alt = 0, cur_class = -1;
    BOOL have_ctl = FALSE, have_data = FALSE;

    memset(l, 0, sizeof(*l));
    l->data = 0xff;
    for (d = (struct USBBusDscHead *)cfg; d; d = IUSBSys->USBNextDescriptor(d))
    {
        const uint8 *b = (const uint8 *)d;
        if (d->dh_Type == USBDESC_INTERFACE)
        {
            struct USBBusIntDsc *i = (struct USBBusIntDsc *)d;
            cur_if = i->id_InterfaceID;
            cur_alt = i->id_AltSetting;
            cur_class = i->id_Class;
            if (!have_ctl && i->id_Class == USB_CLASS_COMM && i->id_Subclass == USB_CDC_SUBCLASS_ETHERNET)
            {
                have_ctl = TRUE;
                l->ctl = cur_if;
            }
        }
        else if (d->dh_Type == USB_DT_CS_INTERFACE && have_ctl && cur_if == l->ctl && d->dh_Length >= 4)
        {
            if (b[2] == USB_CDC_UNION_TYPE && d->dh_Length >= 5) l->data = b[4];
            else if (b[2] == USB_CDC_ETHERNET_TYPE) l->mac_idx = b[3];
        }
        else if (d->dh_Type == USBDESC_ENDPOINT && have_ctl)
        {
            struct USBBusEPDsc *e = (struct USBBusEPDsc *)d;
            uint8 type = e->ed_Attributes & USBEPATRM_TRANSFERTYPE;
            if (cur_if == l->ctl && type == USBEPTT_INTERRUPT && (e->ed_Address & USBEPADR_DIR_IN))
                l->int_addr = e->ed_Address;
            else if (cur_class == USB_CLASS_CDC_DATA && type == USBEPTT_BULK &&
                     (l->data == 0xff || cur_if == l->data) && (!have_data || cur_alt == l->data_alt))
            {
                if (!have_data) { have_data = TRUE; l->data = cur_if; l->data_alt = cur_alt; }
                if (e->ed_Address & USBEPADR_DIR_IN) { if (!l->in_addr) l->in_addr = e->ed_Address; }
                else if (!l->out_addr)
                {
                    l->out_addr = e->ed_Address;
                    l->out_maxpkt = LE_WORD(e->ed_MaxPacketSize) & 0x7ff;
                }
            }
        }
    }
    return have_ctl && have_data && l->in_addr && l->out_addr;
}

/* Claim the function and select its ECM configuration. FALSE: not an ECM
   adapter (nothing kept). TRUE: claimed (u->fkt), set up as far as it got;
   the caller checks the endpoints. */
static BOOL try_function(struct EUnit *u, struct UsbRawFunction *raw)
{
    struct USBBusDevDsc *dd = NULL;
    struct USBBusCfgDsc *cfg = NULL;
    struct ecm_layout l;
    int c, ncfg, cls;

    IUSBSys->USBGetRawFunctionAttrs(raw, USBA_DeviceDesc, &dd, TAG_DONE);
    if (!dd) return FALSE;
    u->vid = LE_WORD(dd->dd_VendorID);
    u->pid = LE_WORD(dd->dd_Product);
    ncfg = dd->dd_NumConfigs;
    cls = dd->dd_Class;
    IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)dd);
    if (cls == 9) return FALSE;                                /* hub */
    if (u->want_vid && (u->vid != u->want_vid || u->pid != u->want_pid)) return FALSE;

    /* a single-configuration device without ECM is not ours: check its
       current configuration without claiming it */
    if (ncfg < 2)
    {
        BOOL ecm;
        IUSBSys->USBGetRawFunctionAttrs(raw, USBA_ConfigurationDesc, &cfg, TAG_DONE);
        if (!cfg) return FALSE;
        ecm = find_ecm(cfg, &l);
        IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);
        cfg = NULL;
        if (!ecm) return FALSE;
    }

    if (!(u->fkt = IUSBSys->USBClaimFunction(raw, (APTR)u, u->notport))) return FALSE;
    for (c = 0; c < ncfg; c++)
    {
        if (!(cfg = IUSBSys->USBFktGetCfgDescriptors(u->usbreq, u->fkt, c, TAG_DONE))) continue;
        if (find_ecm(cfg, &l)) break;
        IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);
        cfg = NULL;
    }
    if (!cfg)
    {
        IUSBSys->USBDeclaimFunction(u->fkt);
        u->fkt = NULL;
        return FALSE;
    }
    LOG("%04lx:%04lx: ECM in configuration %ld (control %ld, data %ld alt %ld, bulk %02lx/%02lx, int %02lx)\n",
        (ULONG)u->vid, (ULONG)u->pid, (LONG)cfg->cd_ConfigID, (LONG)l.ctl, (LONG)l.data,
        (LONG)l.data_alt, (ULONG)l.in_addr, (ULONG)l.out_addr, (ULONG)l.int_addr);
    if (IUSBSys->USBFktSetConfiguration(u->usbreq, u->fkt, cfg, TAG_DONE) != USBSETCONFIG_OK)
    {
        LOG("cannot set configuration %ld\n", (LONG)cfg->cd_ConfigID);
        IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);
        return TRUE;
    }
    IUSBSys->USBFreeDescriptors((struct USBBusDscHead *)cfg);

    u->ctl_ifnum = l.ctl;
    u->out_maxpkt = l.out_maxpkt ? l.out_maxpkt : 64;
    u->ep0 = IUSBSys->USBGetEndPoint(u->fkt, NULL, 0);
    if (!(u->ctl_ifc = IUSBSys->USBGetInterface(u->fkt, l.ctl)) ||
        !(u->data_ifc = IUSBSys->USBGetInterface(u->fkt, l.data)))
    {
        LOG("cannot get the ECM interfaces\n");
        return TRUE;
    }
    if (l.data_alt)
    {
        /* result meaning undocumented: log it; the endpoint lookup below
           fails if the alternate setting did not take */
        LONG rc = IUSBSys->USBIntSetAltSetting(u->usbreq, u->data_ifc, l.data_alt, TAG_DONE);
        LOG("data alternate setting %ld: %ld\n", (LONG)l.data_alt, rc);
    }
    u->ep_in = IUSBSys->USBGetEndPoint(NULL, u->data_ifc, l.in_addr);
    u->ep_out = IUSBSys->USBGetEndPoint(NULL, u->data_ifc, l.out_addr);
    u->ep_int = l.int_addr ? IUSBSys->USBGetEndPoint(NULL, u->ctl_ifc, l.int_addr) : NULL;

    if (!u->have_addr)
    {
        uint8 mac[6];
        if (read_mac(u, l.mac_idx, mac) && !addr_is_zero(mac) && !(mac[0] & 1))
            memcpy(u->dev_addr, mac, 6);
        else
        {
            static const uint8 fallback[6] = { 0x02, 0x45, 0x43, 0x4d, 0x00, 0x01 };
            memcpy(u->dev_addr, fallback, 6);
            LOG("no MAC address string; using a local one (set ECM_MAC to change it)\n");
        }
        memcpy(u->cur_addr, u->dev_addr, 6);
        u->have_addr = TRUE;
    }
    return TRUE;
}

static BOOL usb_attach(struct EUnit *u)
{
    struct UsbRawFunction *f, *next;
    int i;

    /* every unclaimed function, until one has ECM */
    for (f = IUSBSys->USBFindFunction(NULL, TAG_DONE); f; f = next)
    {
        if (try_function(u, f))
        {
            u->rawfkt = f;
            break;
        }
        next = IUSBSys->USBFindFunction(f, TAG_DONE);
        IUSBSys->USBUnlockFunction(f);
    }
    if (!u->rawfkt) return FALSE;
    if (!u->ep0 || !u->ep_in || !u->ep_out) { LOG("ECM endpoints not available\n"); goto fail; }

    for (i = 0; i < NRX; i++)
    {
        u->rxreq[i]->io_EndPoint = u->ep_in;
        u->rx_busy[i] = FALSE;
    }
    for (i = 0; i < NTX; i++)
    {
        u->txreq[i]->io_EndPoint = u->ep_out;
        u->tx_busy[i] = FALSE;
    }
    u->intreq->io_EndPoint = u->ep_int;
    u->int_busy = FALSE;
    u->attached = TRUE;
    u->rx_errors_row = 0;
    /* until the adapter says otherwise (not all send a notification) */
    u->link_up = TRUE;
    u->speed = 100;
    LOG("adapter %04lx:%04lx claimed, MAC %02lx:%02lx:%02lx:%02lx:%02lx:%02lx, packet %ld\n",
        (ULONG)u->vid, (ULONG)u->pid,
        (ULONG)u->cur_addr[0], (ULONG)u->cur_addr[1], (ULONG)u->cur_addr[2],
        (ULONG)u->cur_addr[3], (ULONG)u->cur_addr[4], (ULONG)u->cur_addr[5], (LONG)u->out_maxpkt);
    apply_filter(u);
    return TRUE;

fail:
    usb_release(u);
    return FALSE;
}

static void abort_usb_io(struct EUnit *u)
{
    int i;
    for (i = 0; i < NRX; i++)
        if (u->rx_busy[i])
        {
            IExec->AbortIO((struct IORequest *)u->rxreq[i]);
            IExec->WaitIO((struct IORequest *)u->rxreq[i]);
            u->rx_busy[i] = FALSE;
        }
    for (i = 0; i < NTX; i++)
        if (u->tx_busy[i])
        {
            IExec->AbortIO((struct IORequest *)u->txreq[i]);
            IExec->WaitIO((struct IORequest *)u->txreq[i]);
            u->tx_busy[i] = FALSE;
        }
    if (u->int_busy)
    {
        IExec->AbortIO((struct IORequest *)u->intreq);
        IExec->WaitIO((struct IORequest *)u->intreq);
        u->int_busy = FALSE;
    }
}

static void usb_release(struct EUnit *u)
{
    abort_usb_io(u);
    u->attached = FALSE;
    u->ep0 = u->ep_in = u->ep_out = u->ep_int = NULL;
    if (u->data_ifc) IUSBSys->USBDeclaimInterface(u->data_ifc);
    u->data_ifc = NULL;
    if (u->ctl_ifc) IUSBSys->USBDeclaimInterface(u->ctl_ifc);
    u->ctl_ifc = NULL;
    if (u->fkt) IUSBSys->USBDeclaimFunction(u->fkt);
    u->fkt = NULL;
    if (u->rawfkt) IUSBSys->USBUnlockFunction(u->rawfkt);
    u->rawfkt = NULL;
    u->link_up = FALSE;
}

/* ---------------------------------------------------------------------- */
/* SANA-II plumbing                                                       */

static void reply(struct IOSana2Req *req, BYTE err, ULONG wire)
{
    req->ios2_Req.io_Error = err;
    req->ios2_WireError = wire;
    IExec->ReplyMsg(&req->ios2_Req.io_Message);
}

static void fire_event(struct EUnit *u, ULONG ev)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
        FOR_LIST(&o->event_list, r, rnx)
            if (r->ios2_WireError & ev)
            {
                IExec->Remove((struct Node *)r);
                reply(r, 0, ev);
            }
}

typedef BOOL (*native_copy_fn)(APTR to, APTR from, ULONG n);

/* The AmigaOS 4 way: one hook for all buffer functions, told by the message
   which one is meant. Roadshow's is PowerPC code, so that the emulator is
   out of it. As in gmac.device 0.11. */
typedef ULONG (*native_hook_fn)(struct Hook *hook, APTR object, APTR message);

static void set_hook(struct Opener *o, struct IOSana2Req *r)
{
    struct Sana2Hook *h = r->ios2_Data;
    const Tag *m;

    o->hook = NULL;
    o->hook_rx = o->hook_tx = FALSE;
    if (!h) { reply(r, 0, 0); return; }                 /* back to the functions */
    if (r->ios2_DataLength < sizeof(*h) || !h->s2h_Methods || !h->s2h_Hook.h_Entry)
    { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_GENERIC_ERROR); return; }
    if (!IExec->IsNative((APTR)h->s2h_Hook.h_Entry))    /* no gain: keep the functions */
    { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_GENERIC_ERROR); return; }
    for (m = h->s2h_Methods; *m != TAG_DONE; m++)
    {
        if (*m == S2_CopyToBuff) o->hook_rx = TRUE;
        else if (*m == S2_CopyFromBuff) o->hook_tx = TRUE;
    }
    o->hook = &h->s2h_Hook;
    LOG("native buffer copy hook %08lx (receive %ld, send %ld)\n",
        (ULONG)h->s2h_Hook.h_Entry, (LONG)o->hook_rx, (LONG)o->hook_tx);
    reply(r, 0, 0);
}

static BOOL buf_copy(struct Opener *o, BOOL rx, APTR to, APTR from, ULONG n)
{
    APTR fn = rx ? o->rx_copy : o->tx_copy;

    if (o->hook && (rx ? o->hook_rx : o->hook_tx))
    {
        struct SANA2CopyHookMsg m;
        m.schm_Method = rx ? S2_CopyToBuff : S2_CopyFromBuff;
        m.schm_MsgSize = sizeof(m);
        m.schm_To = to;
        m.schm_From = from;
        m.schm_Size = n;
        /* the hook's object is the request's ios2_Data, the packet: the
           hook takes that end of the copy from here, not from the message */
        return ((native_hook_fn)o->hook->h_Entry)(o->hook, rx ? to : from, &m) != 0;
    }
    if (IExec->IsNative(fn))
        return ((native_copy_fn)fn)(to, from, n) != 0;
    return IExec->EmulateTags(fn,
        ET_RegisterA0, to,
        ET_RegisterA1, from,
        ET_RegisterD0, n,
        TAG_DONE) != 0;
}

static void fill_read(struct Opener *o, struct IOSana2Req *r, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    BOOL raw = (r->ios2_Req.io_Flags & SANA2IOF_RAW) != 0;
    uint8 *data = raw ? frame : frame + ETH_HLEN;
    uint32 dlen = raw ? len : len - ETH_HLEN;
    BOOL bcast = (frame[0] & frame[1] & frame[2] & frame[3] & frame[4] & frame[5]) == 0xff;

    memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
    memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
    memcpy(r->ios2_DstAddr, frame, 6);
    memcpy(r->ios2_SrcAddr, frame + 6, 6);
    r->ios2_PacketType = type;
    r->ios2_DataLength = dlen;
    r->ios2_Req.io_Flags &= ~(SANA2IOF_BCAST | SANA2IOF_MCAST);
    if (bcast) r->ios2_Req.io_Flags |= SANA2IOF_BCAST;
    else if (frame[0] & 1) r->ios2_Req.io_Flags |= SANA2IOF_MCAST;

    if (buf_copy(o, TRUE, r->ios2_Data, data, dlen)) reply(r, 0, 0);
    else reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR);
}

static void deliver(struct EUnit *u, uint8 *frame, uint32 len)
{
    uint16 type = (uint16)(frame[12] << 8 | frame[13]);
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    BOOL taken = FALSE;

    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx)
        {
            if (r->ios2_PacketType == type || (type <= ETH_MTU && r->ios2_PacketType <= ETH_MTU))
            {
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                taken = TRUE;
                break;
            }
        }
    }
    if (!taken)
    {
        u->stats.UnknownTypesReceived++;
        FOR_LIST(&u->openers, o, onx)
            if (!LIST_EMPTY(&o->orphan_list))
            {
                r = (struct IOSana2Req *)o->orphan_list.mlh_Head;
                IExec->Remove((struct Node *)r);
                fill_read(o, r, frame, len);
                break;
            }
    }
}

/* one bulk IN transfer = one Ethernet frame (no FCS) */
static void rx_frame(struct EUnit *u, uint8 *buf, uint32 n)
{
    if (n < ETH_HLEN || n > ETH_MAXFRAME + 4)
    {
        if (n) u->stats.BadData++;
        return;
    }
    if (n > ETH_MAXFRAME) n = ETH_MAXFRAME;    /* tolerate a trailing FCS */
    u->stats.PacketsReceived++;
    deliver(u, buf, n);
}

static void rx_submit(struct EUnit *u, int i)
{
    struct USBIOReq *r = u->rxreq[i];
    if (!u->attached || !u->online || u->rx_busy[i]) return;
    r->io_Command = CMD_READ;
    r->io_Data = u->rxbuf[i];
    r->io_Length = RX_BUF;
    r->io_SetupData = NULL;
    r->io_SetupLength = 0;
    IExec->SendIO((struct IORequest *)r);
    u->rx_busy[i] = TRUE;
}

static void int_submit(struct EUnit *u)
{
    struct USBIOReq *r = u->intreq;
    if (!u->attached || !u->ep_int || u->int_busy) return;
    r->io_Command = CMD_READ;
    r->io_Data = u->intbuf;
    r->io_Length = INT_BUF;
    r->io_SetupData = NULL;
    r->io_SetupLength = 0;
    IExec->SendIO((struct IORequest *)r);
    u->int_busy = TRUE;
}

static int tx_slot(struct EUnit *u)
{
    int i;
    for (i = 0; i < NTX; i++) if (!u->tx_busy[i]) return i;
    return -1;
}

/* FALSE: no free transfer, request untouched */
static BOOL tx_send(struct EUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;
    int i = tx_slot(u);
    uint8 *f;
    uint32 len;
    struct USBIOReq *t;

    if (i < 0) return FALSE;
    f = u->txbuf[i];
    if (r->ios2_Req.io_Flags & SANA2IOF_RAW)
    {
        len = r->ios2_DataLength;
        if (len < ETH_HLEN || len > ETH_MAXFRAME) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        if (!buf_copy(o, FALSE, f, r->ios2_Data, len)) { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    else
    {
        if (r->ios2_DataLength > ETH_MTU) { reply(r, S2ERR_MTU_EXCEEDED, S2WERR_GENERIC_ERROR); return TRUE; }
        memcpy(f, r->ios2_DstAddr, 6);
        memcpy(f + 6, u->cur_addr, 6);
        f[12] = (uint8)(r->ios2_PacketType >> 8);
        f[13] = (uint8)r->ios2_PacketType;
        len = ETH_HLEN + r->ios2_DataLength;
        if (!buf_copy(o, FALSE, f + ETH_HLEN, r->ios2_Data, r->ios2_DataLength))
        { reply(r, S2ERR_NO_RESOURCES, S2WERR_BUFF_ERROR); return TRUE; }
    }
    if (len < ETH_MINFRAME) { memset(f + len, 0, ETH_MINFRAME - len); len = ETH_MINFRAME; }
    /* a frame ending on a packet boundary would need a zero-length packet:
       add one byte instead, as Linux usbnet does (the receiver drops it) */
    if (len % u->out_maxpkt == 0) f[len++] = 0;

    t = u->txreq[i];
    t->io_Command = CMD_WRITE;
    t->io_Data = f;
    t->io_Length = len;
    t->io_SetupData = NULL;
    t->io_SetupLength = 0;
    IExec->SendIO((struct IORequest *)t);
    u->tx_busy[i] = TRUE;
    u->stats.PacketsSent++;
    reply(r, 0, 0);                            /* data copied: done for the caller */
    return TRUE;
}

static void tx_kick(struct EUnit *u)
{
    struct IOSana2Req *r;
    while (!LIST_EMPTY(&u->pending_writes))
    {
        r = (struct IOSana2Req *)u->pending_writes.mlh_Head;
        IExec->Remove((struct Node *)r);
        if (!tx_send(u, r))
        {
            IExec->AddHead((struct List *)&u->pending_writes, (struct Node *)r);
            break;
        }
    }
}

static void fail_all_io(struct EUnit *u, BYTE err, ULONG wire)
{
    struct Opener *o, *onx;
    struct IOSana2Req *r, *rnx;
    FOR_LIST(&u->openers, o, onx)
    {
        FOR_LIST(&o->read_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
        FOR_LIST(&o->orphan_list, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
    }
    FOR_LIST(&u->pending_writes, r, rnx) { IExec->Remove((struct Node *)r); reply(r, err, wire); }
}

static void go_online(struct EUnit *u)
{
    int i;
    if (u->online || !u->attached) return;
    u->online = TRUE;
    apply_filter(u);
    for (i = 0; i < NRX; i++) rx_submit(u, i);
    int_submit(u);
    LOG("online\n");
    fire_event(u, S2EVENT_ONLINE);
}

static void go_offline(struct EUnit *u)
{
    if (!u->online) return;
    u->online = FALSE;
    abort_usb_io(u);
    apply_filter(u);
    fail_all_io(u, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE);
    LOG("offline\n");
    fire_event(u, S2EVENT_OFFLINE);
}

/* the adapter was pulled out: the interface stays up (reads wait, writes
   fail) and carries on when it is plugged back in */
static void detached(struct EUnit *u)
{
    struct IOSana2Req *r, *rnx;
    LOG("adapter unplugged\n");
    usb_release(u);
    FOR_LIST(&u->pending_writes, r, rnx) { IExec->Remove((struct Node *)r); reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_DISCONNECTED); }
    fire_event(u, S2EVENT_HARDWARE);
}

/* CDC notification from the interrupt endpoint */
static void int_done(struct EUnit *u, uint8 *b, uint32 n)
{
    if (n < 8) return;
    if (b[1] == USB_CDC_NOTIFY_NETWORK_CONNECTION)
    {
        BOOL up = (b[2] | b[3] << 8) != 0;
        if (up != u->link_up) LOG("link %s\n", up ? (STRPTR)"up" : (STRPTR)"down");
        u->link_up = up;
    }
    else if (b[1] == USB_CDC_NOTIFY_SPEED_CHANGE && n >= 16)
    {
        uint32 down = le32(b + 8);
        if (down / 1000000 != u->speed)
            LOG("speed %ld Mbit/s\n", (LONG)(down / 1000000));
        u->speed = down / 1000000;
    }
}

/* ---------------------------------------------------------------------- */
/* Commands                                                               */

static const UWORD supported_cmds[] = {
    CMD_READ, CMD_WRITE, CMD_FLUSH, S2_DEVICEQUERY, S2_GETSTATIONADDRESS,
    S2_CONFIGINTERFACE, S2_ADDMULTICASTADDRESS, S2_DELMULTICASTADDRESS,
    S2_MULTICAST, S2_BROADCAST, S2_TRACKTYPE, S2_UNTRACKTYPE, S2_GETTYPESTATS,
    S2_GETSPECIALSTATS, S2_GETGLOBALSTATS, S2_ONEVENT, S2_READORPHAN,
    S2_ONLINE, S2_OFFLINE, S2_ADDMULTICASTADDRESSES, S2_DELMULTICASTADDRESSES,
    S2_SANA2HOOK, NSCMD_DEVICEQUERY, 0
};

static void do_write(struct EUnit *u, struct IOSana2Req *r)
{
    if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); return; }
    if (!u->online || !u->attached) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); return; }
    if (!LIST_EMPTY(&u->pending_writes) || !tx_send(u, r))
        IExec->AddTail((struct List *)&u->pending_writes, (struct Node *)r);
}

static void dispatch(struct EUnit *u, struct IOSana2Req *r)
{
    struct Opener *o = r->ios2_BufferManagement;

    switch (r->ios2_Req.io_Command)
    {
    case CMD_READ:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->read_list, (struct Node *)r);
        break;

    case S2_READORPHAN:
        if (!u->online) { reply(r, S2ERR_OUTOFSERVICE, S2WERR_UNIT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->orphan_list, (struct Node *)r);
        break;

    case CMD_WRITE:
        do_write(u, r);
        break;

    case S2_BROADCAST:
        memset(r->ios2_DstAddr, 0xff, 6);
        do_write(u, r);
        break;

    case S2_MULTICAST:
        if (!(r->ios2_DstAddr[0] & 1)) { reply(r, S2ERR_BAD_ADDRESS, S2WERR_BAD_MULTICAST); break; }
        do_write(u, r);
        break;

    case S2_DEVICEQUERY:
    {
        struct Sana2DeviceQuery q, *dst = r->ios2_StatData;
        if (!dst) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memset(&q, 0, sizeof(q));
        q.SizeAvailable = dst->SizeAvailable;
        q.SizeSupplied = q.SizeAvailable < sizeof(q) ? q.SizeAvailable : sizeof(q);
        q.AddrFieldSize = 48;
        q.MTU = ETH_MTU;
        q.BPS = (u->link_up ? u->speed : 100) * 1000000;
        q.HardwareType = S2WireType_Ethernet;
        q.RawMTU = ETH_MAXFRAME;
        memcpy(dst, &q, q.SizeSupplied);
        reply(r, 0, 0);
        break;
    }

    case S2_GETSTATIONADDRESS:
        memset(r->ios2_SrcAddr, 0, SANA2_MAX_ADDR_BYTES);
        memset(r->ios2_DstAddr, 0, SANA2_MAX_ADDR_BYTES);
        memcpy(r->ios2_SrcAddr, u->cur_addr, 6);
        memcpy(r->ios2_DstAddr, u->dev_addr, 6);
        reply(r, 0, 0);
        break;

    case S2_CONFIGINTERFACE:
        if (u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_IS_CONFIGURED); break; }
        if (!addr_is_zero(r->ios2_SrcAddr) && !(r->ios2_SrcAddr[0] & 1))
            memcpy(u->cur_addr, r->ios2_SrcAddr, 6);
        u->configured = TRUE;
        u->stats.Reconfigurations++;
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_ONLINE:
        if (!u->configured) { reply(r, S2ERR_BAD_STATE, S2WERR_NOT_CONFIGURED); break; }
        go_online(u);
        reply(r, 0, 0);
        break;

    case S2_OFFLINE:
        go_offline(u);
        reply(r, 0, 0);
        break;

    case S2_ADDMULTICASTADDRESS:
    case S2_ADDMULTICASTADDRESSES:
        u->mcast_count++;
        apply_filter(u);
        reply(r, 0, 0);
        break;

    case S2_DELMULTICASTADDRESS:
    case S2_DELMULTICASTADDRESSES:
        if (u->mcast_count) u->mcast_count--;
        apply_filter(u);
        reply(r, 0, 0);
        break;

    case S2_ONEVENT:
    {
        ULONG ev = r->ios2_WireError;
        ULONG ok = S2EVENT_ERROR | S2EVENT_TX | S2EVENT_RX | S2EVENT_ONLINE | S2EVENT_OFFLINE |
                   S2EVENT_BUFF | S2EVENT_HARDWARE | S2EVENT_SOFTWARE;
        if (ev & ~ok) { reply(r, S2ERR_NOT_SUPPORTED, S2WERR_BAD_EVENT); break; }
        if ((ev & S2EVENT_ONLINE) && u->online) { reply(r, 0, S2EVENT_ONLINE); break; }
        if ((ev & S2EVENT_OFFLINE) && !u->online) { reply(r, 0, S2EVENT_OFFLINE); break; }
        IExec->AddTail((struct List *)&o->event_list, (struct Node *)r);
        break;
    }

    case S2_GETGLOBALSTATS:
        if (!r->ios2_StatData) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        memcpy(r->ios2_StatData, &u->stats, sizeof(u->stats));
        reply(r, 0, 0);
        break;

    case S2_GETSPECIALSTATS:
    {
        struct Sana2SpecialStatHeader *h = r->ios2_StatData;
        if (!h) { reply(r, S2ERR_BAD_ARGUMENT, S2WERR_BAD_STATDATA); break; }
        h->RecordCountSupplied = 0;
        reply(r, 0, 0);
        break;
    }

    case S2_TRACKTYPE:
    case S2_UNTRACKTYPE:
        reply(r, 0, 0);
        break;

    case S2_GETTYPESTATS:
        reply(r, S2ERR_BAD_STATE, S2WERR_NOT_TRACKED);
        break;

    case S2_SANA2HOOK:
        set_hook(o, r);
        break;

    case CMD_FLUSH:
    {
        struct Opener *op, *onx;
        struct IOSana2Req *q, *qnx;
        FOR_LIST(&u->openers, op, onx)
        {
            FOR_LIST(&op->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
            FOR_LIST(&op->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
        }
        reply(r, 0, 0);
        break;
    }

    case NSCMD_DEVICEQUERY:
    {
        struct IOStdReq *std = (struct IOStdReq *)r;
        struct NSDeviceQueryResult *res = std->io_Data;
        if (!res || std->io_Length < sizeof(*res)) { reply(r, IOERR_BADLENGTH, 0); break; }
        res->DevQueryFormat = 0;
        res->SizeAvailable = sizeof(*res);
        res->DeviceType = NSDEVTYPE_SANA2;
        res->DeviceSubType = 0;
        res->SupportedCommands = (UWORD *)supported_cmds;
        std->io_Actual = sizeof(*res);
        reply(r, 0, 0);
        break;
    }

    default:
        reply(r, IOERR_NOCMD, S2WERR_GENERIC_ERROR);
        break;
    }
}

/* ---------------------------------------------------------------------- */
/* Unit process                                                           */

static void usb_io_done(struct EUnit *u, struct USBIOReq *r)
{
    int i;
    for (i = 0; i < NRX; i++)
        if (r == u->rxreq[i])
        {
            u->rx_busy[i] = FALSE;
            if (r->io_Error == 0)
            {
                u->rx_errors_row = 0;
                rx_frame(u, u->rxbuf[i], r->io_Actual);
            }
            else if (r->io_Error == USBERR_DETACHED || r->io_Error == IOERR_ABORTED)
                return;
            else
            {
                u->stats.BadData++;
                if (dbg && dbg_left)
                {
                    dbg_left--;
                    LOG("bulk in error %ld, actual %ld\n", (LONG)r->io_Error, (LONG)r->io_Actual);
                }
                if (r->io_Error == USBERR_STALL) IUSBSys->USBEPDestall(u->usbreq, u->ep_in);
                if (++u->rx_errors_row == 10) LOG("bulk in errors (last %ld)\n", (LONG)r->io_Error);
                if (u->rx_errors_row >= 10) return;   /* the 1 s tick retries */
            }
            rx_submit(u, i);
            return;
        }
    if (r == u->intreq)
    {
        u->int_busy = FALSE;
        if (r->io_Error == 0) int_done(u, u->intbuf, r->io_Actual);
        else if (r->io_Error == USBERR_DETACHED || r->io_Error == IOERR_ABORTED) return;
        else if (r->io_Error == USBERR_STALL) IUSBSys->USBEPDestall(u->usbreq, u->ep_int);
        else return;                           /* the 1 s tick retries */
        if (u->online) int_submit(u);
        return;
    }
    for (i = 0; i < NTX; i++)
        if (r == u->txreq[i])
        {
            u->tx_busy[i] = FALSE;
            if (r->io_Error && r->io_Error != IOERR_ABORTED && r->io_Error != USBERR_DETACHED)
            {
                u->tx_errors++;
                if (dbg && dbg_left)
                {
                    dbg_left--;
                    LOG("bulk out error %ld, length %ld\n", (LONG)r->io_Error, (LONG)r->io_Length);
                }
                if (r->io_Error == USBERR_STALL) IUSBSys->USBEPDestall(u->usbreq, u->ep_out);
            }
            return;
        }
}

static void timer_start(struct EUnit *u)
{
    u->treq->Request.io_Command = TR_ADDREQUEST;
    u->treq->Time.Seconds = 1;
    u->treq->Time.Microseconds = 0;
    IExec->SendIO((struct IORequest *)u->treq);
    u->timer_busy = TRUE;
}

static void main_loop(struct EUnit *u)
{
    ULONG portsig = 1UL << u->port->mp_SigBit, iosig = 1UL << u->ioport->mp_SigBit;
    ULONG notsig = 1UL << u->notport->mp_SigBit, tsig = 1UL << u->tport->mp_SigBit;

    timer_start(u);
    for (;;)
    {
        ULONG got = IExec->Wait(portsig | iosig | notsig | tsig | SIGBREAKF_CTRL_C);
        struct IOSana2Req *r;
        struct USBIOReq *io;
        struct USBNotifyMsg *nm;
        BOOL gone = FALSE;

        if ((got & SIGBREAKF_CTRL_C) && u->stop) break;

        IExec->ObtainSemaphore(&u->lock);

        while ((nm = (struct USBNotifyMsg *)IExec->GetMsg(u->notport)))
        {
            if (nm->Type == USBNM_TYPE_FUNCTIONDETACH) gone = TRUE;
            IExec->ReplyMsg((struct Message *)nm);
        }
        while ((io = (struct USBIOReq *)IExec->GetMsg(u->ioport)))
            usb_io_done(u, io);
        if (gone && u->attached) detached(u);

        while ((r = (struct IOSana2Req *)IExec->GetMsg(u->port)))
            dispatch(u, r);

        if (u->online && u->attached) tx_kick(u);

        if ((got & tsig) && IExec->CheckIO((struct IORequest *)u->treq))
        {
            IExec->WaitIO((struct IORequest *)u->treq);
            u->timer_busy = FALSE;
            if (!u->attached)
            {
                /* plugged back in? */
                if (usb_attach(u))
                {
                    int i;
                    LOG("adapter back\n");
                    if (u->online)
                    {
                        apply_filter(u);
                        for (i = 0; i < NRX; i++) rx_submit(u, i);
                        int_submit(u);
                    }
                }
            }
            else
            {
                int i;
                if (u->rx_errors_row >= 10) u->rx_errors_row = 0;
                if (u->online)
                {
                    for (i = 0; i < NRX; i++) rx_submit(u, i);
                    int_submit(u);
                }
            }
            timer_start(u);
        }

        IExec->ReleaseSemaphore(&u->lock);
    }

    if (u->timer_busy)
    {
        IExec->AbortIO((struct IORequest *)u->treq);
        IExec->WaitIO((struct IORequest *)u->treq);
        u->timer_busy = FALSE;
    }
}

static BOOL hw_start(struct EUnit *u)
{
    char buf[128];
    int i;

    if (get_env("ECM_DEBUG", buf, sizeof(buf)) && buf[0] == '1')
    {
        /* create it, then keep it open shared so it can be read meanwhile */
        if (!get_env("ECM_LOG", buf, sizeof(buf)))
        {
            buf[0] = 0;
            memcpy(buf, "RAM:cdcecm.log", 15);
        }
        if ((logfh = IDOS->Open(buf, MODE_NEWFILE)))
        {
            IDOS->Close(logfh);
            logfh = IDOS->Open(buf, MODE_READWRITE);
        }
        dbg = TRUE;
    }
    LOG("%s starting\n", VSTRING);

    if (get_env("ECM_MAC", buf, sizeof(buf)) && parse_mac(buf, u->dev_addr) && !(u->dev_addr[0] & 1))
    {
        memcpy(u->cur_addr, u->dev_addr, 6);
        u->have_addr = TRUE;
        LOG("MAC address from ECM_MAC\n");
    }
    u->want_vid = u->want_pid = 0;
    if (get_env("ECM_DEVICE", buf, sizeof(buf)))
    {
        int k = 0, v;
        uint32 x = 0;
        for (; buf[k] && buf[k] != ':'; k++) if ((v = hexval(buf[k])) >= 0) x = x << 4 | v;
        u->want_vid = x;
        x = 0;
        if (buf[k] == ':') for (k++; buf[k]; k++) if ((v = hexval(buf[k])) >= 0) x = x << 4 | v;
        u->want_pid = x;
        LOG("only adapter %04lx:%04lx\n", (ULONG)u->want_vid, (ULONG)u->want_pid);
    }

    if (!(u->port = IExec->CreateMsgPort())) return FALSE;
    if (!(u->usbport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->ioport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->notport = IExec->CreateMsgPort())) return FALSE;

    if (!(u->tport = IExec->CreateMsgPort())) return FALSE;
    if (!(u->treq = (struct TimeRequest *)IExec->CreateIORequest(u->tport, sizeof(struct TimeRequest)))) return FALSE;
    if (IExec->OpenDevice("timer.device", UNIT_MICROHZ, (struct IORequest *)u->treq, 0) != 0) return FALSE;
    u->timer_open = TRUE;

    if (!(u->usbreq = IExec->CreateIORequest(u->usbport, sizeof(struct IORequest)))) return FALSE;
    if (IExec->OpenDevice("usbsys.device", 0, u->usbreq, 0) != 0)
    { LOG("cannot open usbsys.device\n"); return FALSE; }
    u->usb_open = TRUE;
    if (!(IUSBSys = (struct USBSysIFace *)IExec->GetInterface((struct Library *)u->usbreq->io_Device, "main", 1, NULL)))
    { LOG("no usbsys interface\n"); return FALSE; }

    for (i = 0; i < NRX; i++)
    {
        if (!(u->rxreq[i] = IUSBSys->USBAllocRequest(u->usbreq, TAG_DONE))) return FALSE;
        u->rxreq[i]->io_Message.mn_ReplyPort = u->ioport;
        if (!(u->rxbuf[i] = IExec->AllocVecTags(RX_BUF, AVT_Type, MEMF_SHARED, TAG_DONE))) return FALSE;
    }
    for (i = 0; i < NTX; i++)
    {
        if (!(u->txreq[i] = IUSBSys->USBAllocRequest(u->usbreq, TAG_DONE))) return FALSE;
        u->txreq[i]->io_Message.mn_ReplyPort = u->ioport;
        if (!(u->txbuf[i] = IExec->AllocVecTags(TX_BUF, AVT_Type, MEMF_SHARED, TAG_DONE))) return FALSE;
    }

    if (!(u->intreq = IUSBSys->USBAllocRequest(u->usbreq, TAG_DONE))) return FALSE;
    u->intreq->io_Message.mn_ReplyPort = u->ioport;
    if (!(u->intbuf = IExec->AllocVecTags(INT_BUF, AVT_Type, MEMF_SHARED, TAG_DONE))) return FALSE;

    if (!usb_attach(u))
    {
        LOG("no CDC-ECM adapter found\n");
        return FALSE;
    }
    return TRUE;
}

static void hw_stop(struct EUnit *u)
{
    int i;
    if (IUSBSys)
    {
        usb_release(u);
        if (u->intreq) IUSBSys->USBFreeRequest(u->intreq);
        u->intreq = NULL;
        for (i = 0; i < NRX; i++)
        {
            if (u->rxreq[i]) IUSBSys->USBFreeRequest(u->rxreq[i]);
            u->rxreq[i] = NULL;
        }
        for (i = 0; i < NTX; i++)
        {
            if (u->txreq[i]) IUSBSys->USBFreeRequest(u->txreq[i]);
            u->txreq[i] = NULL;
        }
        IExec->DropInterface((struct Interface *)IUSBSys);
        IUSBSys = NULL;
    }
    for (i = 0; i < NRX; i++) { if (u->rxbuf[i]) IExec->FreeVec(u->rxbuf[i]); u->rxbuf[i] = NULL; }
    for (i = 0; i < NTX; i++) { if (u->txbuf[i]) IExec->FreeVec(u->txbuf[i]); u->txbuf[i] = NULL; }
    if (u->intbuf) IExec->FreeVec(u->intbuf);
    u->intbuf = NULL;
    if (u->usb_open) IExec->CloseDevice(u->usbreq);
    u->usb_open = FALSE;
    if (u->usbreq) IExec->DeleteIORequest(u->usbreq);
    u->usbreq = NULL;
    if (u->timer_open) IExec->CloseDevice((struct IORequest *)u->treq);
    u->timer_open = FALSE;
    if (u->treq) IExec->DeleteIORequest((struct IORequest *)u->treq);
    u->treq = NULL;
    if (u->tport) IExec->DeleteMsgPort(u->tport);
    u->tport = NULL;
    if (u->notport)
    {
        struct Message *m;
        while ((m = IExec->GetMsg(u->notport))) IExec->ReplyMsg(m);
        IExec->DeleteMsgPort(u->notport);
    }
    u->notport = NULL;
    if (u->ioport) IExec->DeleteMsgPort(u->ioport);
    u->ioport = NULL;
    if (u->usbport) IExec->DeleteMsgPort(u->usbport);
    u->usbport = NULL;
    if (u->port) IExec->DeleteMsgPort(u->port);
    u->port = NULL;
    if (logfh) { LOG("stopped\n"); IDOS->Close(logfh); }
    logfh = ZERO;
}

static int32 unit_proc(STRPTR args, int32 len, struct ExecBase *sysbase)
{
    struct EUnit *u = gunit;
    (void)args; (void)len; (void)sysbase;

    u->init_ok = hw_start(u);
    if (!u->init_ok)
    {
        hw_stop(u);
        IExec->Forbid();
        IExec->Signal(u->parent, 1UL << u->parent_sig);
        return 0;
    }
    IExec->Signal(u->parent, 1UL << u->parent_sig);

    main_loop(u);

    IExec->ObtainSemaphore(&u->lock);
    go_offline(u);
    IExec->ReleaseSemaphore(&u->lock);
    hw_stop(u);
    IExec->Forbid();
    IExec->Signal(u->parent, 1UL << u->parent_sig);
    return 0;
}

static BOOL unit_start(struct EUnit *u)
{
    BOOL ok;

    if (!DOSBase)
    {
        if (!(DOSBase = IExec->OpenLibrary("dos.library", 50))) return FALSE;
        if (!(IDOS = (struct DOSIFace *)IExec->GetInterface(DOSBase, "main", 1, NULL)))
        { IExec->CloseLibrary(DOSBase); DOSBase = NULL; return FALSE; }
    }
    u->configured = u->online = u->link_up = u->full_duplex = u->attached = FALSE;
    u->have_addr = FALSE;
    u->speed = 0;
    u->mcast_count = 0;
    memset(u->dev_addr, 0, 6);
    memset(u->cur_addr, 0, 6);
    memset(&u->stats, 0, sizeof(u->stats));

    u->parent = IExec->FindTask(NULL);
    if ((u->parent_sig = IExec->AllocSignal(-1)) < 0) return FALSE;
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = FALSE;

    u->task = (struct Task *)IDOS->CreateNewProcTags(
        NP_Entry, unit_proc,
        NP_Name, "cdcecm.device unit 0",
        NP_Priority, 5,
        NP_StackSize, 32768,
        TAG_DONE);
    if (!u->task) { IExec->FreeSignal(u->parent_sig); return FALSE; }

    IExec->Wait(1UL << u->parent_sig);
    ok = u->init_ok;
    IExec->FreeSignal(u->parent_sig);
    if (!ok) u->task = NULL;
    return ok;
}

static void unit_stop(struct EUnit *u)
{
    if (!u->task) return;
    u->parent = IExec->FindTask(NULL);
    u->parent_sig = IExec->AllocSignal(-1);
    IExec->SetSignal(0, 1UL << u->parent_sig);
    u->stop = TRUE;
    IExec->Signal(u->task, SIGBREAKF_CTRL_C);
    IExec->Wait(1UL << u->parent_sig);
    IExec->FreeSignal(u->parent_sig);
    u->task = NULL;
}

/* ---------------------------------------------------------------------- */
/* Device interface                                                       */

static uint32 mgr_Obtain(struct DeviceManagerInterface *Self) { return ++Self->Data.RefCount; }
static uint32 mgr_Release(struct DeviceManagerInterface *Self) { return --Self->Data.RefCount; }

static BPTR do_expunge(void)
{
    BPTR seg;
    if (gbase->dev.dd_Library.lib_OpenCnt)
    {
        gbase->dev.dd_Library.lib_Flags |= LIBF_DELEXP;
        return ZERO;
    }
    seg = gbase->seglist;
    IExec->Remove(&gbase->dev.dd_Library.lib_Node);
    if (IDOS) IExec->DropInterface((struct Interface *)IDOS);
    if (DOSBase) IExec->CloseLibrary(DOSBase);
    IDOS = NULL; DOSBase = NULL;
    if (gunit) IExec->FreeVec(gunit);
    gunit = NULL;
    IExec->DeleteLibrary(&gbase->dev.dd_Library);
    return seg;
}

static APTR mgr_Expunge(struct DeviceManagerInterface *Self)
{
    (void)Self;
    return (APTR)do_expunge();
}

static const struct TagItem *next_tag(const struct TagItem **tp)
{
    const struct TagItem *t;
    while ((t = *tp))
    {
        switch (t->ti_Tag)
        {
        case TAG_DONE: *tp = NULL; return NULL;
        case TAG_IGNORE: *tp = t + 1; break;
        case TAG_MORE: *tp = (const struct TagItem *)t->ti_Data; break;
        case TAG_SKIP: *tp = t + 1 + t->ti_Data; break;
        default: *tp = t + 1; return t;
        }
    }
    return NULL;
}

static VOID mgr_Open(struct DeviceManagerInterface *Self, struct IORequest *ior, uint32 unitnum, uint32 flags)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct EUnit *u;
    struct Opener *o = NULL;
    const struct TagItem *tags, *t;
    (void)Self;

    gbase->dev.dd_Library.lib_OpenCnt++;
    ior->io_Error = IOERR_OPENFAIL;

    if (unitnum != 0 || ior->io_Message.mn_Length < sizeof(struct IOSana2Req))
        goto fail;

    IExec->ObtainSemaphore(&gbase->lock);
    u = gunit;
    if (u->u.unit_OpenCnt && ((flags & SANA2OPF_MINE) || (u->u.unit_flags & UNITF_ACTIVE)))
    { ior->io_Error = IOERR_UNITBUSY; goto fail_locked; }

    if (!(o = IExec->AllocVec(sizeof(*o), MEMF_PUBLIC | MEMF_CLEAR))) goto fail_locked;
    new_list(&o->read_list);
    new_list(&o->orphan_list);
    new_list(&o->event_list);
    o->prom = (flags & SANA2OPF_PROM) != 0;
    tags = r->ios2_BufferManagement;
    while ((t = next_tag(&tags)))
    {
        if (t->ti_Tag == S2_CopyToBuff) o->rx_copy = (APTR)t->ti_Data;
        else if (t->ti_Tag == S2_CopyFromBuff) o->tx_copy = (APTR)t->ti_Data;
    }
    if (!o->rx_copy || !o->tx_copy) goto fail_locked;

    if (u->u.unit_OpenCnt == 0)
    {
        new_list(&u->openers);
        new_list(&u->pending_writes);
        if (!unit_start(u)) goto fail_locked;
    }

    IExec->ObtainSemaphore(&u->lock);
    IExec->AddTail((struct List *)&u->openers, (struct Node *)o);
    if (o->prom) apply_filter(u);
    IExec->ReleaseSemaphore(&u->lock);

    if (flags & SANA2OPF_MINE) u->u.unit_flags |= UNITF_ACTIVE;
    u->u.unit_OpenCnt++;
    r->ios2_BufferManagement = o;
    ior->io_Unit = &u->u;
    ior->io_Error = 0;
    gbase->dev.dd_Library.lib_Flags &= ~LIBF_DELEXP;
    IExec->ReleaseSemaphore(&gbase->lock);
    return;

fail_locked:
    IExec->ReleaseSemaphore(&gbase->lock);
fail:
    if (o) IExec->FreeVec(o);
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    gbase->dev.dd_Library.lib_OpenCnt--;
}

static APTR mgr_Close(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct IOSana2Req *r = (struct IOSana2Req *)ior;
    struct EUnit *u = (struct EUnit *)ior->io_Unit;
    struct Opener *o = r->ios2_BufferManagement;
    struct IOSana2Req *q, *qnx;
    (void)Self;

    IExec->ObtainSemaphore(&gbase->lock);
    IExec->ObtainSemaphore(&u->lock);
    FOR_LIST(&o->read_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->orphan_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    FOR_LIST(&o->event_list, q, qnx) { IExec->Remove((struct Node *)q); reply(q, IOERR_ABORTED, 0); }
    IExec->Remove((struct Node *)o);
    if (o->prom) apply_filter(u);
    IExec->ReleaseSemaphore(&u->lock);
    IExec->FreeVec(o);

    if (--u->u.unit_OpenCnt == 0)
    {
        u->u.unit_flags &= ~UNITF_ACTIVE;
        unit_stop(u);
    }
    ior->io_Device = (struct Device *)-1;
    ior->io_Unit = (struct Unit *)-1;
    IExec->ReleaseSemaphore(&gbase->lock);

    if (--gbase->dev.dd_Library.lib_OpenCnt == 0 && (gbase->dev.dd_Library.lib_Flags & LIBF_DELEXP))
        return (APTR)do_expunge();
    return NULL;
}

static VOID mgr_BeginIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct EUnit *u = (struct EUnit *)ior->io_Unit;
    (void)Self;
    ior->io_Message.mn_Node.ln_Type = NT_MESSAGE;
    ior->io_Flags &= ~IOF_QUICK;
    IExec->PutMsg(u->port, &ior->io_Message);
}

static BOOL remove_if_in(struct MinList *l, struct IORequest *ior)
{
    struct MinNode *n, *nx;
    FOR_LIST(l, n, nx)
        if (n == (struct MinNode *)ior)
        {
            IExec->Remove((struct Node *)n);
            return TRUE;
        }
    return FALSE;
}

static VOID mgr_AbortIO(struct DeviceManagerInterface *Self, struct IORequest *ior)
{
    struct EUnit *u = (struct EUnit *)ior->io_Unit;
    struct Opener *o = ((struct IOSana2Req *)ior)->ios2_BufferManagement;
    BOOL found;
    (void)Self;

    IExec->ObtainSemaphore(&u->lock);
    IExec->Disable();
    found = remove_if_in((struct MinList *)&u->port->mp_MsgList, ior);
    IExec->Enable();
    if (!found) found = remove_if_in(&o->read_list, ior) || remove_if_in(&o->orphan_list, ior) ||
                        remove_if_in(&o->event_list, ior) || remove_if_in(&u->pending_writes, ior);
    if (found) reply((struct IOSana2Req *)ior, IOERR_ABORTED, 0);
    IExec->ReleaseSemaphore(&u->lock);
}

static const APTR mgr_vectors[] = {
    (APTR)mgr_Obtain,
    (APTR)mgr_Release,
    NULL,
    NULL,
    (APTR)mgr_Open,
    (APTR)mgr_Close,
    (APTR)mgr_Expunge,
    NULL,
    (APTR)mgr_BeginIO,
    (APTR)mgr_AbortIO,
    (APTR)-1
};

static const struct TagItem mgr_tags[] = {
    { MIT_Name, (Tag)"__device" },
    { MIT_VectorTable, (Tag)mgr_vectors },
    { MIT_Version, 1 },
    { TAG_DONE, 0 }
};

static const uint32 dev_interfaces[] = { (uint32)mgr_tags, 0 };

static struct Library *dev_init(struct Library *lib, BPTR seglist, struct ExecIFace *iexec)
{
    struct EBase *b = (struct EBase *)lib;

    IExec = iexec;
    gbase = b;
    b->seglist = seglist;
    lib->lib_Node.ln_Type = NT_DEVICE;
    lib->lib_Node.ln_Pri = 0;
    lib->lib_Node.ln_Name = (STRPTR)DEVNAME;
    lib->lib_Flags = LIBF_SUMUSED | LIBF_CHANGED;
    lib->lib_Version = VERSION;
    lib->lib_Revision = REVISION;
    lib->lib_IdString = (STRPTR)VSTRING;
    IExec->InitSemaphore(&b->lock);

    if (!(gunit = IExec->AllocVec(sizeof(struct EUnit), MEMF_PUBLIC | MEMF_CLEAR)))
        return NULL;
    IExec->InitSemaphore(&gunit->lock);
    new_list(&gunit->openers);
    new_list(&gunit->pending_writes);
    b->unit = gunit;
    return lib;
}

static const struct TagItem create_tags[] = {
    { CLT_DataSize, sizeof(struct EBase) },
    { CLT_InitFunc, (Tag)dev_init },
    { CLT_Interfaces, (Tag)dev_interfaces },
    { TAG_DONE, 0 }
};

static const char __attribute__((used)) verstag[] = "$VER: " VSTRING;

const struct Resident __attribute__((used)) dev_resident = {
    RTC_MATCHWORD,
    (struct Resident *)&dev_resident,
    (APTR)(&dev_resident + 1),
    RTF_NATIVE | RTF_AUTOINIT,
    VERSION,
    NT_DEVICE,
    0,
    DEVNAME,
    VSTRING,
    (APTR)create_tags
};
