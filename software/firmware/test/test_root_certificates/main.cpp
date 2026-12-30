// The root certificates that the OSSM trusts (certs/roots.pem). The firmware
// looks a root up by its name and then uses its key, so these tests know a root
// by the SHA-256 of its key (DER), as root_certificates.py does.
#include <unity.h>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../test_artifact_install/mbedtls/sha256.h"

struct Root {
    const char *name, *key;
};

// Our servers lead to these or may lead to them; root_certificates.py says
// which server needs which. Without one of them an OSSM can lose sign-in,
// updates or the broker, and an update could not bring the root back.
constexpr Root NEEDED[] = {
    {"DigiCert Global Root CA",
     "aff988906dde12955d9bebbf928fdcc31cce328d5b9384f21c8941ca26e20391"},
    {"DigiCert Global Root G2",
     "8bb593a93be1d0e8a822bb887c547890c3e706aad2dab76254f97fb36b82fc26"},
    {"DigiCert Global Root G3",
     "b94c198300cec5c057ad0727b70bbe91816992256439a7b32f4598119dda9c97"},
    {"DigiCert TLS RSA4096 Root G5",
     "6a97b51c8219e93e5dec64bad5806cdeb0f8355be47e757010b702456e01aafd"},
    {"DigiCert TLS ECC P384 Root G5",
     "a02fafa192c8cb81cb1341554f9c05b71cca2a890b0d1298d683647c961efbdf"},
    {"ISRG Root X1",
     "0b9fa5a59eed715c26c1020c711b4f6ec42d58b0015e14337a39dad301c5afc3"},
    {"ISRG Root X2",
     "762195c225586ee6c0237456e2107dc54f1efc21f61a792ebd515913cce68332"},
    {"GlobalSign Root CA",
     "2bcee858158cf5465fc9d76f0dfa312fef25a4dca8501da9b46b67d1fbfa1b64"},
    {"GTS Root R1",
     "871a9194f4eed5b312ff40c84c1d524aed2f778bbff25f138cf81f680a7adc67"},
    {"GTS Root R2",
     "55f77de41c03792428f8d518c55104225be43a5598d926a528ad653e1ccec7bf"},
    {"GTS Root R3",
     "4179edd981ef747477b49626408af43daa2ca7ab7f9e082c1060f84096774348"},
    {"GTS Root R4",
     "9847e5653e5e9e847516e5cb818606aa7544a19be67fd7366d506988e8d84347"},
    {"AAA Certificate Services",
     "bd153ed7b0434f6886b17bce8bbe84ed340c7132d702a8f4fa318f756ecbd6f3"},
    {"USERTrust RSA Certification Authority",
     "c784333d20bcd742b9fdc3236f4e509b8937070e73067e254dd3bf9c45bf4dde"},
    {"USERTrust ECC Certification Authority",
     "2021917e98263945c859c43f1d73cb4139053c414fa03ca3bc7ee88614298f3b"},
    {"Sectigo Public Server Authentication Root R46",
     "0e8bb18bbeefb381be21bfc1a206d317298462ad104855f04a0542699708d3d4"},
    {"Sectigo Public Server Authentication Root E46",
     "b0b56335468561f5bb9fa12d801784a633a572705d34f32b643445dfa8b005d1"},
    {"GlobalSign Root CA - R3",
     "706bb1017c855c59169bad5c1781cf597f12d2cad2f63d1a4aa37493800ffb80"},
    {"GlobalSign ECC Root CA - R5",
     "7e0ead76bb6819dc2f54511a84354f6e8b307b9dd82058ea6c004f01d9dda5df"},
    {"GlobalSign Root CA - R6",
     "682747f8ba621b87cdd3bc295ed5cabce722a1c0c0363d1d68b38928d2787f1e"},
    {"GlobalSign Root R46",
     "ae7f962cb9e6a7dbf7b833fb18fa9b71a89175df949c232b6a9ef7cb3df2bbfc"},
    {"GlobalSign Root E46",
     "e04a022ce32f4ccf2c7f6046287b828a32a909f5e751447f83fd2c71f6fd8173"},
    {"SSL.com TLS RSA Root CA 2022",
     "2bcf553a66f570900ddd32ba6dfe1ecc06c9182d662dc1b60e1f7b767c2bdd54"},
    {"SSL.com TLS ECC Root CA 2022",
     "1bf00d5c8f13c094dd17e00504cf0888850f12fd067fa1f92c0fdbf60b86e321"},
};

// Mozilla no longer trusts these for websites, or they have ended. None of our
// servers leads there.
constexpr Root DROPPED[] = {
    {"AffirmTrust Commercial",
     "6c464b9a5b233a5e874da765c26f045010d2ddcff45794f0b4c7e4aafa501495"},
    {"AffirmTrust Networking",
     "94072ad3f58f70f93098e5a5f6c04c96c710bd849d83184919ae90eb890ae400"},
    {"AffirmTrust Premium",
     "c7f43b4cf5b71568294f822b53762605f6ddd15cadece739e9e2c3cba61e9d67"},
    {"AffirmTrust Premium ECC",
     "3219b09114ff495a3eb6eb00c2efeab34002ae5f0a56c7679ea087a3fa037e4f"},
    {"Atos TrustedRoot 2011",
     "e5ca37bc7b6c361979bc6b123ca9a1db019046d7ff5f57dfb854b19d10b0682f"},
    {"Baltimore CyberTrust Root",
     "63d9af9b47b1064d49a10e7b7fd566dbc8caa399459bfc2829c571ad8c6ef34a"},
    {"Buypass Class 2 Root CA",
     "5955ae291574a931342cf7450e16652ede1e0fb3097e1571dfac11c915601564"},
    {"Buypass Class 3 Root CA",
     "b03d87b056d08cc9d4e675ef19ca83ab53532168a8258598be72e6d85c7dd7c1"},
    {"Certigna",
     "510d20e5c47f63cf666b20f61af62bc099a42ac824ffa443a2da7c90b1808a91"},
    {"Certigna Root CA",
     "8e8046ec4cac015a507ce0d2d0154a4b40e8e42b3165cfa546571435112d17e5"},
    {"certSIGN ROOT CA",
     "dbc1e3a15238a0483bcdb8fdec616e03e705a48e2a501157cadf3b9c7311c5e5"},
    {"DST Root CA X3",
     "563b3caf8cfef34c2335caf560a7a95906e8488462eb75ac59784830df9e5b2b"},
    {"E-Tugra Certification Authority",
     "c1ad1b1898ec395048df070bfa217e25c913bed8ca6b73de085528846a0103c1"},
    {"emSign ECC Root CA - C3",
     "eabc185c4e82d942b1a5978ba3c0181487d6b3b9974e5c49f72f6d0bd9637150"},
    {"emSign ECC Root CA - G3",
     "8d417db2dd8bf5e3084d1e3f196d583849d81bdd4c00c70b9d39369e96b8c782"},
    {"emSign Root CA - C1",
     "b7408b4d2be0238ba37004dd34e276c6019bd2f24c9db7d4980f5f6c359a4bcc"},
    {"Entrust Root Certification Authority",
     "6dbfae00d37b9cd73f8fb47de65917af00e0dddf42dbceac20c17c0275ee2095"},
    {"Entrust Root Certification Authority - EC1",
     "fea2b7d645fba73d753c1ec9a7870c40e1f7b0c561e927b985bf711866e36f22"},
    {"Entrust Root Certification Authority - G2",
     "76ee8590374c715437bbca6bba6028eadde2dc6dbbb8c3f610e851f11d1ab7f5"},
    {"Entrust Root Certification Authority - G4",
     "36d7c79f3d089a0ff79972d90923dea5ca76b4ccbaf7c2751cb152e9494f52d0"},
    {"Entrust.net Certification Authority (2048)",
     "1ea3c5e43ed66c2da2983a42a4a79b1e906786ce9f1b58621419a00463a87d38"},
    {"ePKI Root Certification Authority",
     "62554c17005543b237215f04268dcd2fd1c470240ad3c8660e25ae2c59630f55"},
    {"GLOBALTRUST 2020",
     "fee8af929175687f4638a3fc983db8ecd0e5e2a83e737f3fb77b4c22fcbac0a6"},
    {"Hellenic Academic and Research Institutions RootCA 2011",
     "1a7a3a1a68dd2361e3f3bb855f3b26fcd88b197d8dd4de06cf1b362ac89ec13b"},
    {"Hongkong Post Root CA 1",
     "36c22314131a5fbf1b70ea4ccf4bc13a777d938ec65e1da24e3c2cfd01d3d163"},
    {"Network Solutions Certificate Authority",
     "32d180ed31c935589ec9dbbb722123b883b5fc2dc10f9fca3a95d77e1bfcb534"},
    {"QuoVadis Root CA 1 G3",
     "86a68f050034126a540d39db2c5f917ef66a94fb9619fa1ecd827cea46ba0cb0"},
    {"QuoVadis Root CA 2",
     "8fd112c3c8370f147d5ccd3a7d865eb8dd540783bac69fc60088e3743ff33378"},
    {"QuoVadis Root CA 3",
     "0c7acaa710226720bbc940349ee2e6148652a89dbf406a232c895f6dc78ebb9a"},
    {"QuoVadis Root CA 3 G3",
     "f3438e23b3ce532522facf307923f58fd18608e9ba7addc30e952b43c49616c3"},
    {"Secure Global CA",
     "2596904dc4d699ae20c2cef4dce47f285937d77464ac370746f52dea76ba0c28"},
    {"SecureSign RootCA11",
     "bb4128ec9620f2d2a49ce8e2c4e257aebad93a0f11c56b5fa4b00e23759fa39d"},
    {"SecureTrust CA",
     "77290717614b25f12964ebdb38b5f83caadc0f6c36b0777f880fc6dee1d339cc"},
    {"Security Communication RootCA1",
     "2a4212605aa3e8aecb0fc19806cf3b40b53b95f1a34dbbd6e3ed27230324abb3"},
    {"Staat der Nederlanden EV Root CA",
     "951ee046fa83316e6786c08c44f13b4ca2ead2d2644d63314391c0cc70887d0d"},
    {"SwissSign Gold CA - G2",
     "40fcfc28875dccbfebcbdf6cd7433312da63c4efcf3bd7b1b505c22020ae0274"},
    {"SwissSign Silver CA - G2",
     "9318226f8c83afe47f5f47c24f59ce12dba8c73b181bee6b2ea1f40a06bc1869"},
    {"TeliaSonera Root CA v1",
     "10ba3485ca8bb6880ab9531a4063e4001555561c7f2e055165f49b2d74fc5f6b"},
    {"TrustCor ECA-1",
     "7afe4b071a2f1f46f8ba944a26d584d5960b92fb48c3ba1b7cab84905f32aacd"},
    {"TrustCor RootCert CA-1",
     "ea87f462deefffbd7775aa2a4b7e0fcb91c22eee6df69ed90100ccc73b311476"},
    {"TrustCor RootCert CA-2",
     "c63d68c648a18b77641c427a669d61c9768a55f4fcd0322eac96c57700299cf1"},
    {"Trustwave Global Certification Authority",
     "2e06cae1fc20b200e6fb748557a4444bec9317dfff2e4151669e0f7944f0a9e0"},
    {"Trustwave Global ECC P256 Certification Authority",
     "497128fc90656b87290482b223efb72240fe9c421e79938de5f8110cb0be9056"},
    {"Trustwave Global ECC P384 Certification Authority",
     "828b0eeff24654e8ff5841a29dd5d4e3ed30952ca43425a79283407208d39d16"},
    {"XRamp Global Certification Authority",
     "051cf9fa95e40e9b83edaeda6961f6168c7879c4660172479cdd51ab03cea62b"},
};

std::string sha256(const std::string &bytes) {
    mbedtls_sha256_context sha;
    unsigned char digest[32];
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts_ret(&sha, 0);
    mbedtls_sha256_update_ret(
        &sha, reinterpret_cast<const unsigned char *>(bytes.data()),
        bytes.size());
    mbedtls_sha256_finish_ret(&sha, digest);
    std::string hex;
    for (const unsigned char byte : digest) {
        hex += "0123456789abcdef"[byte >> 4];
        hex += "0123456789abcdef"[byte & 15];
    }
    return hex;
}

void addBase64(std::string &bytes, unsigned &bits, int &count,
               const std::string &line) {
    static const std::string DIGITS =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (const char digit : line) {
        const std::size_t value = DIGITS.find(digit);
        if (value == std::string::npos) continue;  // = at the end
        bits = bits << 6 | value;
        if ((count += 6) >= 8) bytes += char(bits >> (count -= 8));
    }
}

// The elements inside a DER element, each with its own header.
std::vector<std::string> children(const std::string &der) {
    const auto byte = [&](std::size_t at) {
        return static_cast<unsigned char>(der.at(at));
    };
    const auto inside = [&](std::size_t at, std::size_t &size) {
        size = byte(at + 1);
        at += 2;
        if (size < 0x80) return at;
        std::size_t digits = size & 0x7f;
        for (size = 0; digits > 0; --digits) size = size << 8 | byte(at++);
        return at;
    };
    std::vector<std::string> found;
    std::size_t size;
    for (std::size_t at = inside(0, size); at < der.size();) {
        const std::size_t end = inside(at, size) + size;
        found.push_back(der.substr(at, end - at));
        at = end;
    }
    return found;
}

// Every root in the file: its subject by the SHA-256 of its key.
std::map<std::string, std::string> subjects;
int certificates = 0;

void setUp() {
    if (certificates > 0) return;
    std::ifstream file(std::filesystem::path(__FILE__).parent_path() /
                       "../../certs/roots.pem");
    TEST_ASSERT_TRUE_MESSAGE(file.is_open(), "certs/roots.pem");
    std::string der;
    unsigned bits = 0;
    int count = -1;  // no certificate has begun
    for (std::string line; std::getline(file, line);) {
        if (line == "-----BEGIN CERTIFICATE-----") {
            der.clear();
            count = 0;
        } else if (line == "-----END CERTIFICATE-----") {
            // version, serial number, signature, issuer, validity, subject, key
            const auto parts = children(children(der).at(0));
            subjects[sha256(parts.at(6))] = parts.at(5);
            ++certificates;
            count = -1;
        } else if (count >= 0) {
            addBase64(der, bits, count, line);
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(certificates > 0, "certs/roots.pem is empty");
}

void tearDown() {}

void test_every_root_that_our_servers_need_is_in_the_list() {
    for (const Root &root : NEEDED)
        TEST_ASSERT_TRUE_MESSAGE(subjects.count(root.key), root.name);
}

void test_no_dropped_root_has_come_back() {
    for (const Root &root : DROPPED)
        TEST_ASSERT_FALSE_MESSAGE(subjects.count(root.key), root.name);
}

// The firmware takes the first root with the name it looks for. It would never
// find the second one.
void test_every_root_has_a_name_and_a_key_of_its_own() {
    std::set<std::string> names;
    for (const auto &root : subjects) names.insert(root.second);
    TEST_ASSERT_EQUAL(certificates, names.size());
    TEST_ASSERT_EQUAL(certificates, subjects.size());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_every_root_that_our_servers_need_is_in_the_list);
    RUN_TEST(test_no_dropped_root_has_come_back);
    RUN_TEST(test_every_root_has_a_name_and_a_key_of_its_own);
    return UNITY_END();
}
