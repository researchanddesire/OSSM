# Root certificates

The OSSM trusts a server only when the server's certificate leads to a root
certificate in its list. There is one list for sign-in, updates and the broker,
`software/firmware/certs/roots.pem`. An OSSM that lacks the root of a server
can't reach that server, and if the server is the one with the updates, no
update can bring the root later.

## Who renews the list, and when

Whoever prepares the release:

- with the first release of every year;
- when a build says "Renew the root certificates before the next release";
- before the dashboard, the storage of updates or the broker moves to another
  certificate authority. The list comes first: the server may move only when
  OSSMs have had time to load a release that knows the new root.

## How

1. Look where our servers lead. For each host, the issuer of the last
   certificate has to be in the list:

   ```sh
   openssl s_client -connect HOST:443 -showcerts </dev/null
   ```

   Look also at the authorities that the server may use next. A root that is new
   there goes into `NEEDED_ROOTS` in `software/firmware/root_certificates.py`
   and into the native test `test/test_root_certificates`.
2. Make the file again. The script needs Mozilla's list twice, from two sources,
   and compares them:

   ```sh
   python3 -m pip install --upgrade certifi
   curl -o mozilla.pem https://curl.se/ca/cacert.pem
   python3 software/firmware/root_certificates.py mozilla.pem
   ```

   It prints every root that comes in or goes out. Add the ones that go out to
   `DROPPED` in the native test, so that they stay out.
3. Try the release on an OSSM: sign-in, the broker, and a whole update over
   Wi-Fi.

## When a build refuses the list

A build compares the end of every root with the day of its commit, not with
today. So an old commit always builds, and only a commit made after a root's end
is refused:

- **None of our servers needs the root:** delete it from `certs/roots.pem`, or
  renew the whole file.
- **It is in `NEEDED_ROOTS`:** look where our servers lead first (step 1). If
  none leads to it any more, take it off `NEEDED_ROOTS`, the native test and the
  file. If one still does, keep it and add its name to `NEEDED_AFTER_THEIR_END`.
  Servers led to DST Root CA X3 for three years after its end.

## An OSSM that was off for years

It connects as before, as long as our servers still lead to a root in its list.
The OSSM itself compares no dates (`CONFIG_MBEDTLS_HAVE_TIME_DATE` is off), so
neither a wrong clock nor the end of a root can lock it out.
