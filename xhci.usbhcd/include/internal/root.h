// SPDX-License-Identifier: MPL-2.0
#pragma once

static ULONG packetLength(struct Controller* host)
{
    return (host->ports + 8) / 8;
}

static ULONG portChanges(ULONG state)
{
    return ((state >> 17) & 3) | ((state >> 20) & 4) | ((state >> 17) & 8) | ((state >> 17) & 16);
}

static ULONG portStatus(ULONG state)
{
    ULONG status = state & 0x1b;
    unsigned speed = (state >> 10) & 15;
    if (((state >> 5) & 15) == 3) {
        status |= USBHUB_PORTSTATUSF_SUSPENDED;
    }
    if (state & (1u << 9)) {
        status |= USBHUB_PORTSTATUSF_POWERED;
    }
    if (speed == 3) {
        status |= USBHUB_PORTSTATUSF_HIGHSPEED;
    } else if (speed == 2) {
        status |= USBHUB_PORTSTATUSF_LOWSPEED;
    }

    return status | (portChanges(state) << 16);
}

static UBYTE* portReg(struct Controller* host, unsigned port)
{
    return host->op + 0x400 + 16 * (host->first_port + port - 2);
}

static BOOL rootChanges(struct Controller* host, struct USBIOReqHCD* io)
{
    unsigned bytes = packetLength(host);
    UBYTE* status = io->io_Data;
    memset(status, 0, bytes);
    BOOL changed = 0;
    for (unsigned port = 1; port <= host->ports; ++port) {
        ULONG state = host->pci->pci_inl(portReg(host, port));
        if (portChanges(state)) {
            status[port / 8] |= 1u << (port % 8);
            changed = 1;
        }
    }
    io->io_Actual = changed ? bytes : 0;
    return changed;
}

static LONG portRequest(struct Controller* host, unsigned port, BOOL set, unsigned feature)
{
    if (!port || port > host->ports) {
        return USBERR_STALL;
    }

    UBYTE* reg = portReg(host, port);
    ULONG state = host->pci->pci_inl(reg);
    // Keep power, indicators and wake policy. Never echo unrelated W1C bits.
    ULONG value = state & ((1u << 9) | (3u << 14) | (7u << 25));
    if (feature == USBFEAT_HUB_PORT_POWER) {
        value = (value & ~(1u << 9)) | (set ? 1u << 9 : 0);
    } else if (set && feature == USBFEAT_HUB_PORT_RESET) {
        value |= 1u << 4;
    } else if (!set && feature == USBFEAT_HUB_PORT_ENABLE) {
        value |= 2;
    } else if (!set && feature >= 16 && feature <= 20) {
        static const UBYTE changeBits[] = {17, 18, 22, 20, 21};
        value |= 1u << changeBits[feature - 16];
    } else {
        return USBERR_STALL;
    }

    host->pci->pci_outl(value, reg);
    return 0;
}

static LONG rootControl(struct Controller* host, struct USBIOReqHCD* io)
{
    io->io_Actual = 0;
    UBYTE* setup = io->io_SetupData;
    if (!setup || io->io_SetupLength != 8 || (!io->io_Data && io->io_Length)) {
        return IOERR_BADLENGTH;
    }

    UWORD value = setup[2] | (setup[3] << 8);
    UWORD index = setup[4] | (setup[5] << 8);
    UWORD request_length = setup[6] | (setup[7] << 8);
    ULONG size = 0;
    UBYTE descriptor[71] = {0};
    unsigned bytes = packetLength(host);
    switch ((setup[0] << 8) | setup[1]) {
        case 0x8006:
            if (value == 0x0100) {
                static const UBYTE device[] = {18, 1, 0, 2, 9, 0, 1, 64, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1};
                size = sizeof(device);
                memcpy(descriptor, device, size);
            } else if (value == 0x0200) {
                const UBYTE config[] = {
                    9, 2, 25, 0, 1, 1, 0, 0xc0, 0, 9, 4, 0, 0, 1, 9, 0, 0, 0, 7, 5, 0x81, 3, bytes, 0, 12};
                size = sizeof(config);
                memcpy(descriptor, config, size);
            } else {
                return USBERR_STALL;
            }
            break;
        case 0xa006:
            if (value != 0x2900) {
                return USBERR_STALL;
            }
            size = 7 + 2 * bytes;
            descriptor[0] = size;
            descriptor[1] = USBDESC_HUB;
            descriptor[2] = host->ports;
            descriptor[3] = 8 | (host->power_switching ? 1 : 2);
            descriptor[5] = 10;
            for (unsigned i = 1; i <= host->ports; ++i) {
                ULONG state = host->pci->pci_inl(portReg(host, i));
                if (state & (1u << 30)) {
                    descriptor[7 + i / 8] |= 1u << (i % 8);
                }
            }
            memset(descriptor + 7 + bytes, 255, bytes);
            break;
        case 0x0005:
            if (value > 127 || index || request_length) {
                return USBERR_STALL;
            }
            host->address = value;
            break;
        case 0x0009:
            if (value > 1 || index || request_length) {
                return USBERR_STALL;
            }
            host->configured = value;
            break;
        case 0x8008:
            descriptor[0] = host->configured;
            size = 1;
            break;
        case 0x8000:
            descriptor[0] = 1;
            size = 2;
            break;
        case 0xa000:
            size = 4;
            break;
        case 0xa300: {
            if (value || !index || index > host->ports) {
                return USBERR_STALL;
            }
            ULONG state = host->pci->pci_inl(portReg(host, index));
            ULONG result = portStatus(state);
            size = 4;
            for (unsigned i = 0; i < size; ++i) {
                descriptor[i] = result >> (i * 8);
            }
            break;
        }
        case 0x2301:
        case 0x2303:
            if (request_length) {
                return USBERR_STALL;
            }
            return portRequest(host, index, setup[1] == 3, value);
        default:
            return USBERR_STALL;
    }

    if (size > request_length) {
        size = request_length;
    }
    if (size > io->io_Length) {
        size = io->io_Length;
    }
    if (size) {
        memcpy(io->io_Data, descriptor, size);
    }
    io->io_Actual = size;
    return 0;
}
