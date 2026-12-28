%*=+--+=#=+--            SwiftPilot Autopilot Software            --+=#=+--+=#*%
%               Copyright (C) 2020 Black Swift Technologies LLC.               %
%                                                                              %
%    SPDX-License-Identifier: MPL-2.0                                          %
%                                                                              %
%    This Source Code Form is subject to the terms of the Mozilla Public       %
%    License, v. 2.0. If a copy of the MPL was not distributed with this       %
%    file, You can obtain one at https://mozilla.org/MPL/2.0/.                 %
%                                                                              %
%                                 Jack Elston                                  %
%                          elstonj@blackswifttech.com                          %
%                                                                              %
%*=+--+=#=+--                 --+=#=+--+=#=+--                    --+=#=+--+=#*%
function data = load_data (filename)

	fid = fopen(filename);
	if fid < 0
	  fprintf(1,'Could not open file %s\n for reading.',filename)
		return
	end

	label_str = fgetl(fid);
	fclose(fid);

	label_str = label_str(2:end);
	labels = strsplit(label_str,',');

	content = load(filename);
	
	for i=1:length(labels)
	  fprintf(1,'creating %s\n',labels{i});
		eval(['data.' labels{i} ' = content(:,' num2str(i) ');']);
	end
