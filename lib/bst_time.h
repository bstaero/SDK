/*=+--+=#=+--         SwiftCore Flight Management Software        --+=#=+--+=#*\
|               Copyright (C) 2025 Black Swift Technologies LLC.               |
|                                                                              |
|    SPDX-License-Identifier: MPL-2.0                                          |
|                                                                              |
|    This Source Code Form is subject to the terms of the Mozilla Public       |
|    License, v. 2.0. If a copy of the MPL was not distributed with this       |
|    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 |
|                                                                              |
\*=+--+=#=+--                 --+=#=+--+=#=+--                    --+=#=+--+=#*/
#ifndef BST_TIME_H
#define BST_TIME_H

#include <stddef.h>
#include <time.h>
#include <signal.h>

#define MILLI2NANO  1000000.0f
#define SEC2NANO    1000000000.0f
#define SEC2MICRO   1000000.0f

#define HZ2MILLI(hz) (1000.0f / (float)(hz))

class TimeStamp {
	public:
		TimeStamp(const size_t s = 0, const size_t us = 0);
		~TimeStamp();

		void stamp();

		bool operator == (const TimeStamp & t) const;
		bool operator != (const TimeStamp & t) const;
		bool operator >  (const TimeStamp & t) const;
		bool operator <  (const TimeStamp & t) const;

		TimeStamp & operator =  (const TimeStamp & t);
		TimeStamp & operator =  (const long & t);
		TimeStamp & operator += (const TimeStamp & m);
		TimeStamp & operator -= (const TimeStamp & m);
		TimeStamp & operator += (const long & m);
		TimeStamp & operator -= (const long & m);

		TimeStamp operator + (const long & m) const;
		TimeStamp operator - (const long & m) const;
		long operator + (const TimeStamp & a) const;
		long operator - (const TimeStamp & a) const;

		double diff(const TimeStamp & a) const;
		double time() const;
		double secOfDay() const;

		size_t get_seconds() const;
		size_t get_usec() const;

	private:
		size_t seconds;
		size_t usec;
};

class IntervalTimer {
	public:
		IntervalTimer(float rate = 0, struct sigevent * sePtr = NULL);
		~IntervalTimer();

		void start();
		void stop();

		void setRunRate(float rate);
		float getRunRate() const;

	private:
		float run_rate;

#ifdef __linux__
		timer_t timer_id;
		bool timer_created;
#endif
		struct sigevent sev;
		bool has_custom_event;
};

#endif
