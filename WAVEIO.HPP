#ifndef _WAVEIO_HPP_
#define _WAVEIO_HPP_

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * Small RIFF/WAVE reader for uncompressed PCM and IEEE-float audio.
 * Samples are converted to normalized floats and channels are averaged to
 * mono, which is the representation used by PVLAB's analysis stage.
 */
class WaveReader
{
public:
    WaveReader() : m_file(NULL), m_dataOffset(0), m_dataSize(0),
        m_sampleRate(0), m_channels(0), m_blockAlign(0), m_bitsPerSample(0),
        m_validBitsPerSample(0), m_format(0), m_sampleBytes(0), m_frames(0)
    {}

    ~WaveReader() { Close(); }

    void Close()
    {
        if (m_file != NULL)
            fclose(m_file);
        m_file = NULL;
    }

    bool Open(const char* filename)
    {
        Close();
        m_dataOffset = m_dataSize = m_sampleRate = 0;
        m_channels = m_blockAlign = m_bitsPerSample = 0;
        m_validBitsPerSample = m_format = m_sampleBytes = m_frames = 0;

        m_file = fopen(filename, "rb");
        if (m_file == NULL)
            return false;

        if (fseek(m_file, 0, SEEK_END) != 0)
            return Fail();
        long fileLength = ftell(m_file);
        if (fileLength < 12 || fseek(m_file, 0, SEEK_SET) != 0)
            return Fail();

        unsigned char riff[12];
        if (fread(riff, 1, sizeof(riff), m_file) != sizeof(riff) ||
            memcmp(riff, "RIFF", 4) != 0 || memcmp(riff + 8, "WAVE", 4) != 0)
            return Fail();

        unsigned long riffEnd = 8UL + ReadU32(riff + 4);
        if (riffEnd < 12 || riffEnd > (unsigned long)fileLength)
            return Fail();

        bool haveFormat = false;
        bool haveData = false;
        unsigned long position = 12;
        while (position <= riffEnd && riffEnd - position >= 8)
        {
            unsigned char chunk[8];
            if (fseek(m_file, (long)position, SEEK_SET) != 0 ||
                fread(chunk, 1, sizeof(chunk), m_file) != sizeof(chunk))
                return Fail();
            unsigned long chunkSize = ReadU32(chunk + 4);
            unsigned long body = position + 8;
            if (chunkSize > riffEnd - body)
                return Fail();

            if (memcmp(chunk, "fmt ", 4) == 0)
            {
                if (chunkSize < 16 || fseek(m_file, (long)body, SEEK_SET) != 0)
                    return Fail();
                unsigned char format[40];
                unsigned long toRead = chunkSize < sizeof(format) ? chunkSize : sizeof(format);
                if (fread(format, 1, toRead, m_file) != toRead)
                    return Fail();

                unsigned short tag = ReadU16(format);
                m_channels = ReadU16(format + 2);
                m_sampleRate = ReadU32(format + 4);
                m_blockAlign = ReadU16(format + 12);
                m_bitsPerSample = ReadU16(format + 14);
                m_validBitsPerSample = m_bitsPerSample;

                if (tag == 0xFFFE)
                {
                    static const unsigned char guidTail[12] = {
                        0x00, 0x00, 0x10, 0x00, 0x80, 0x00,
                        0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71
                    };
                    if (chunkSize < 40 || ReadU16(format + 16) < 22 ||
                        memcmp(format + 28, guidTail, sizeof(guidTail)) != 0 ||
                        format[26] != 0 || format[27] != 0)
                        return Fail();
                    tag = ReadU16(format + 24);
                    m_validBitsPerSample = ReadU16(format + 18);
                    if (m_validBitsPerSample == 0)
                        m_validBitsPerSample = m_bitsPerSample;
                }

                if (tag != 1 && tag != 3)
                    return Fail(); // compressed codecs are intentionally unsupported
                m_format = tag;
                haveFormat = true;
            }
            else if (memcmp(chunk, "data", 4) == 0 && !haveData)
            {
                m_dataOffset = body;
                m_dataSize = chunkSize;
                haveData = true;
            }

            unsigned long paddedSize = chunkSize + (chunkSize & 1UL);
            if (paddedSize < chunkSize || paddedSize > riffEnd - body)
                break; // an unpadded final chunk is legal in some files
            position = body + paddedSize;
        }

        if (!haveFormat || !haveData || m_channels == 0 || m_sampleRate == 0 ||
            m_blockAlign == 0 || m_validBitsPerSample == 0 ||
            m_validBitsPerSample > m_bitsPerSample)
            return Fail();

        if (m_format == 1)
        {
            if (m_bitsPerSample != 8 && m_bitsPerSample != 16 &&
                m_bitsPerSample != 24 && m_bitsPerSample != 32)
                return Fail();
        }
        else if ((m_bitsPerSample != 32 && m_bitsPerSample != 64) ||
                 m_validBitsPerSample != m_bitsPerSample)
            return Fail();

        m_sampleBytes = (m_bitsPerSample + 7) / 8;
        if ((unsigned long)m_blockAlign < (unsigned long)m_channels * m_sampleBytes)
            return Fail();

        m_frames = m_dataSize / m_blockAlign;
        /* fseek uses signed long on the supported 32-bit MinGW target. */
        if (m_dataOffset > 0x7FFFFFFFUL || m_dataSize > 0x7FFFFFFFUL - m_dataOffset)
            return Fail();

        return m_frames != 0;
    }

    unsigned long SampleRate() const { return m_sampleRate; }
    unsigned long Channels() const { return m_channels; }
    unsigned long FrameCount() const { return m_frames; }

    bool ReadMonoSamples(unsigned long firstFrame, unsigned long count, float* output)
    {
        if (m_file == NULL || output == NULL || firstFrame > m_frames ||
            count > m_frames - firstFrame)
            return false;
        if (count == 0)
            return true;

        unsigned long offset = m_dataOffset + firstFrame * m_blockAlign;
        if (offset > 0x7FFFFFFFUL || fseek(m_file, (long)offset, SEEK_SET) != 0)
            return false;

        unsigned long bufferSize = count * m_blockAlign;
        if (m_blockAlign != 0 && bufferSize / m_blockAlign != count)
            return false;
        unsigned char* samples = new unsigned char[bufferSize];
        if (samples == NULL)
            return false;
        bool ok = fread(samples, 1, bufferSize, m_file) == bufferSize;
        if (ok)
        {
            for (unsigned long frame = 0; frame < count; ++frame)
            {
                double sum = 0.0;
                const unsigned char* source = samples + frame * m_blockAlign;
                for (unsigned long channel = 0; channel < m_channels; ++channel)
                    sum += DecodeSample(source + channel * m_sampleBytes);
                output[frame] = (float)(sum / (double)m_channels);
            }
        }
        delete[] samples;
        return ok;
    }

private:
    static unsigned short ReadU16(const unsigned char* p)
    {
        return (unsigned short)(p[0] | ((unsigned short)p[1] << 8));
    }

    static unsigned long ReadU32(const unsigned char* p)
    {
        return (unsigned long)p[0] | ((unsigned long)p[1] << 8) |
            ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
    }

    bool Fail()
    {
        Close();
        return false;
    }

    double DecodeSample(const unsigned char* p) const
    {
        if (m_format == 3)
        {
            if (m_bitsPerSample == 32)
            {
                unsigned long raw = ReadU32(p);
                float value;
                memcpy(&value, &raw, sizeof(value));
                return (double)value;
            }
            double value;
            memcpy(&value, p, sizeof(value));
            return value;
        }

        unsigned long raw = 0;
        for (unsigned long i = 0; i < m_sampleBytes; ++i)
            raw |= (unsigned long)p[i] << (8 * i);
        unsigned long shift = m_bitsPerSample - m_validBitsPerSample;
        raw >>= shift;
        double value;
        double scale = 1.0;
        for (unsigned long bit = 0; bit < m_validBitsPerSample; ++bit)
            scale *= 2.0;

        if (m_bitsPerSample == 8)
        {
            value = (double)raw - scale / 2.0;
        }
        else
        {
            double sign = scale / 2.0;
            value = (double)raw;
            if (value >= sign)
                value -= scale;
        }
        return value / (scale / 2.0);
    }

    FILE* m_file;
    unsigned long m_dataOffset;
    unsigned long m_dataSize;
    unsigned long m_sampleRate;
    unsigned long m_channels;
    unsigned long m_blockAlign;
    unsigned long m_bitsPerSample;
    unsigned long m_validBitsPerSample;
    unsigned long m_format;
    unsigned long m_sampleBytes;
    unsigned long m_frames;
};

#endif // _WAVEIO_HPP_
