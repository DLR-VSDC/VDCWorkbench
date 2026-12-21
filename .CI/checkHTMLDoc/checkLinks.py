#!/usr/bin/env python
# -*- coding: utf-8 -*-

'''
Copyright (C) 2020-2025, Modelica Association and contributors
Copyright (C) 2026, Modelica Association and contributors; Department of Vehicle System Dynamics and Control, DLR Institute of Vehicle Concepts
All rights reserved.

Check Modelica HTML documentation for link validity
'''

import re
import os
import json
try:
    import urllib2
except ImportError:
    import urllib.request as urllib2
from urllib.parse import quote    # Python 2: from urllib import quote
import ssl

from concurrent.futures import ProcessPoolExecutor as PoolExecutor

# See https://haacked.com/archive/2004/10/25/usingregularexpressionstomatchhtml.aspx/
PATTERN = re.compile(
    r'</?\w+((\s+\w+(\s*=\s*(?:\\"(.|\n)*?\\"|\'(.|\n)*?\'|[^\'">\s]+))?)+\s*|\s*)/?>',
    re.IGNORECASE)
# DOI-Regex: http(s)://doi.org/..., http(s)://dx.doi.org/... and http(s)://www.doi.org/...
# (incl. possible suffixes such as #, ?, etc.)
DOI_PATTERN = re.compile(r'^https?://(?:dx\.|www\.)?doi\.org/', re.IGNORECASE)
# Further persistent-identifier resolvers that are not requested at all, for the very
# same reason as the DOI links above - see _checkURL()
SKIP_PATTERNS = (DOI_PATTERN,
                 re.compile(r'^https?://hdl\.handle\.net/', re.IGNORECASE))
# Timeout in seconds for each single request
TIMEOUT = 30
# Optional: verify a DOI at the resolver of doi.org instead of skipping it entirely.
# Enable it in the CI job with the environment variable CHECK_DOI_LINKS, see
# .github/workflows/checkCron.yml
VERIFY_DOI = os.environ.get('CHECK_DOI_LINKS', '').lower() in ('1', 'on', 'true')
# Extract of the DOI itself out of a link to one of the DOI resolvers
DOI_EXTRACT = re.compile(r'^https?://(?:dx\.|www\.)?doi\.org/(.+?)(?:[#?]|$)', re.IGNORECASE)
# Handle record of the DOI as JSON, filtered to the URL of the publisher
HANDLE_API = 'https://doi.org/api/handles/{0}?type=URL'

def _isSkipped(url):
    '''Check whether the URL must not be requested at all - see _checkURL()'''
    return any(pattern.match(url) for pattern in SKIP_PATTERNS)

def _isAccepted(rc):
    '''Check for the HTTP codes that urlopen() reports as success, i.e. 2xx and 3xx'''
    return rc is not None and 200 <= rc < 400

def _checkDOI(url):
    '''Check a DOI at the resolver of doi.org instead of at the publisher page.

    https://doi.org/api/handles/<doi> answers the handle record of the DOI as JSON,
    where responseCode 100 means "handle exists" and its URL value is the link to the
    publisher. Only the unambiguous answers are reported: a DOI that the resolver does
    not know is an error, whereas a resolver that is unreachable, busy (429) or broken
    (5xx) gives no information about the reference and is hence reported as unchecked.
    '''
    match = DOI_EXTRACT.match(url)
    if match is None:
        return (url, 0)   # no recognizable DOI
    api_url = HANDLE_API.format(quote(match.group(1), safe=';/()'))
    try:
        headers = {'Accept': 'application/json',
                   'User-Agent': 'VDCWorkbench-link-check'}
        response = urllib2.urlopen(urllib2.Request(api_url, None, headers),
                                   timeout=TIMEOUT)
        record = json.loads(response.read().decode('utf-8'))
        code = record.get('responseCode')
        if code is None:
            return (url, None)   # unexpected answer - no statement about the DOI
        # 100 = handle exists, 101 = handle not found
        return (url, 200 if code == 100 else 404)
    except urllib2.HTTPError as e:
        # Only 404 of the resolver says that this DOI does not exist
        return (url, e.code if e.code == 404 else None)
    except:
        return (url, None)   # resolver not reachable - no statement about the DOI

def _getFileURLs(file_name):
    urls = []
    with open(file_name) as file:
        i = 1
        for line in file:
            for match in PATTERN.finditer(line):
                tag = match.group(0)
                tag = tag.strip('< >')
                if tag.split(' ')[0].lower() != 'a':
                    continue
                url = re.search(r'(?<=href=\\")http.*?(?=\\")', tag)
                if url is None:
                    continue
                url = url.group(0)
                if url in urls:
                    continue
                urls.append(url)
            i = i + 1
    return {file_name: urls}

def _getURLs(path):
    urls = {}
    for subdir, _, files in os.walk(path):
        for file in files:
            if os.path.splitext(file)[1] == '.mo':
                file_name = os.path.join(subdir, file)
                urls.update(_getFileURLs(file_name))
    return urls

def _checkURL(url):
    # A DOI is a persistent identifier that only redirects to the page of the publisher,
    # which in turn rejects the automated access of this check (403, 429) or answers
    # with e.g. "202 Accepted". None of these codes says anything about the validity of
    # the reference. Hence the DOI is either verified at its resolver - see _checkDOI() -
    # or it is skipped before any request is sent (per design, because of the persistency
    # of the DOI).
    if VERIFY_DOI and DOI_PATTERN.match(url):
        return _checkDOI(url)
    if _isSkipped(url):
        print('WARNING: Skip DOI-Link (per design, because of persistency): {0}'.format(url))
        # None means "not checked", as opposed to a fake code of a checked URL
        return (url, None)
    try:
        rc = urllib2.urlopen(url, timeout=TIMEOUT).getcode()
        return (url, rc)
    except urllib2.HTTPError as e:
        # Request failed, try it once more with a user agent below
        rc = e.code
    except:
        rc = 0
    try:
        headers = {'User-Agent': 'Mozilla/5.0 (Windows NT 6.1; Win64; x64)'}
        rc = urllib2.urlopen(urllib2.Request(url, None, headers),
                             context=ssl._create_unverified_context(),
                             timeout=TIMEOUT).getcode()
    except urllib2.HTTPError as e:
        rc = e.code
        if rc == 429:
            # Ignore too many requests
            rc = 200
        elif rc in (301, 302):
            # Handle redirect errors
            rc = urllib2.build_opener(urllib2.HTTPCookieProcessor).open(url).code
    except:
        rc = 0
    return (url, rc)

def checkLinks(path):
    if os.path.isdir(path):
        urls = _getURLs(path)
    elif os.path.isfile(path):
        urls = _getFileURLs(path)
    else:
        return 1

    all_urls = set()
    for url_list in urls.values():
        all_urls.update(url_list)

    errors = 0
    unchecked = 0
    with PoolExecutor(max_workers=8) as executor:
        for url, rc in executor.map(_checkURL, all_urls):
            if rc is None:
                # The URL was intentionally left unchecked, see _isSkipped/_checkDOI
                unchecked = unchecked + 1
                continue
            if not _isAccepted(rc):
                errors = errors + 1
                # Only get first match for file name
                file_name = next(file_name for file_name, url_list in urls.items() if url in url_list)
                print('File "{0}": Error {1}for URL "{2}"'.format(file_name, '' if rc == 0 else str(rc) + ' ', url))
    print('Checked {0} of {1} URL(s), {2} of them not checked by design.'.format(
        len(all_urls) - unchecked, len(all_urls), unchecked))
    return errors
