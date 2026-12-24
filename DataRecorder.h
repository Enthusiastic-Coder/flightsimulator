/// This file belongs solely to Mohamed Jebara [jebaramo@gmail.com] and any use of this file
/// is strictly forbidden. At no such time has permission been granted for this file to be copied
/// used or released publicly to be used on any work or derivate work.
/// Any copy's on your machine must be deleted.
/// (C) Copyright 2014 Mohamed Jebara

#pragma once

#include <QByteArray>
#include <QString>
#include <optional>
#include <string>
#include <vector>
#include <jibbs/vector/vector3.h>
#include <jibbs/math/Quarternion.h>
#include <jibbs/gps/GPSLocation.h>
#include <jibbs/boundary/BoundaryHelperT.h>

template<typename TArchive>
class IDataRecordable
{
public:
	virtual void setRecorderHook(TArchive& a) = 0;

};

class DataRecorder
{
public:
    struct FileInfo
    {
        unsigned int version = 0;
        quint64 payloadBytes = 0;
        double duration = 0;
        QByteArray schema;
    };
    // Reads the header and final timestamp only. Full validation is in load().
    static std::optional<FileInfo> inspect(const QString& filename);
    bool accepts(const FileInfo& file) const;

	virtual ~DataRecorder() = default;

	struct DataValue
	{
		enum ValueType
		{
			__NONE = 0,
			__INT,
			__FLOAT,
			__DOUBLE
		};

		DataValue()
		{
			Value.fValue = NULL;
			Value.dValue = NULL;
			Value.iValue = NULL;
			Type = __NONE;
		}

		DataValue(const int &v)
		{
			Type = __INT;
			Value.iValue = const_cast<int*>(&v);
		}

		DataValue(const float &v)
		{
			Type = __FLOAT;
			Value.fValue = const_cast<float*>(&v);
		}

		DataValue(const double &v)
		{
			Type = __DOUBLE;
			Value.dValue = const_cast<double*>(&v);
		}

		union
		{
			int* iValue;
			float* fValue;
			double* dValue;
		} Value;
	
		ValueType Type;

        unsigned char* data() const
		{
            switch (Type)
            {
            case __INT: return reinterpret_cast<unsigned char*>(Value.iValue);
            case __FLOAT: return reinterpret_cast<unsigned char*>(Value.fValue);
            case __DOUBLE: return reinterpret_cast<unsigned char*>(Value.dValue);
            default: return nullptr;
            }
		}

		size_t size() const
		{
			if( Type == __INT )
				return sizeof(int);

			if( Type == __FLOAT )
				return sizeof(float);

			if( Type == __DOUBLE )
				return sizeof(double);

			return 0;
		}
	};

	template<class T>
    int addDataRef( const Vector3<T>& pdata )
	{
		int offset = addDataRef(pdata.x);
		addDataRef(pdata.y);
		addDataRef(pdata.z);
		return offset;
	}

	template<class T>
	int addDataRef( const Quarternion<T>& pdata )
	{
		int offset = addDataRef(pdata.n);
		addDataRef(pdata.v);
		return offset;
	}

	int addDataRef( const GPSLocation& pdata )
	{
		int offset = addDataRef(pdata._lat);
		addDataRef(pdata._lng);
		addDataRef(pdata._height);
		return offset;
	}

	int addDataRef( const PlaneF& pdata )
	{
		int offset = addDataRef(pdata.D);
		addDataRef(pdata.N);
		addDataRef(pdata.Q);
		return offset;
	}

	int addDataRef( const QuadPlaneBoundaryT& pBoundary )
	{
		int offset = addDataRef(pBoundary[0]);
		addDataRef(pBoundary[1]);
		addDataRef(pBoundary[2]);
		addDataRef(pBoundary[3]);
		addDataRef(pBoundary.getPlane());
		return offset;
	}

	int addDataRef(DataValue data);
    void addOptionalDataRef(DataValue data, bool discrete = false, unsigned int sinceVersion = 1, int discreteMax = 1);
    bool hasRecording() const { return !_records.empty(); }
    void recordInitialSample();
	void record(double dt);
	virtual bool moveFirst();
	virtual bool moveNext(double dt);
    bool seek(double seconds);
	double timeSoFar() const { return _time; }
    double totalTime() const;
	void reset();
    bool save(const QString& filename, QString* error = nullptr) const;
	bool load(std::string sfilename);

protected:
    std::optional<Vector3D> sampleDoubleVector(int offset, double seconds) const;
    virtual void interpolateChannels(const unsigned char*, const unsigned char*, double) {}
    virtual double interpolateDouble(int offset, double start, double end, double fraction) const;

private:
    struct Record
    {
        double time;
        std::vector<unsigned char> payload;
    };
    struct Field
    {
        DataValue value;
        bool discrete = false;
        unsigned int sinceVersion = 1;
        int discreteMax = 1;
    };

    void apply(const Record& record);
    void appendSample(double time);
    void interpolate(const Record& start, const Record& end);
    bool validPayload(const std::vector<unsigned char>& payload) const;
    QByteArray schemaDigest(unsigned int version) const;
    size_t payloadSizeForVersion(unsigned int version) const;

    double _time = 0.0;
    std::vector<Record> _records;
    std::vector<Field> _schema;
    std::vector<unsigned char> _legacyDefaults;
    size_t _blockSize = 0;
    bool _atEnd = false;
};
