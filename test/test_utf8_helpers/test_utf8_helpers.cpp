#include <gtest/gtest.h>

#include <helpers/UTF8Helpers.h>

TEST(UTF8Helpers, KeepsCompleteNameWithinLimit) {
  const char* name = "Example RPT 🔋🇵🇱";

  EXPECT_EQ(24u, mesh::validUtf8PrefixLength(name, 24));
}

TEST(UTF8Helpers, StopsBeforeCodePointCrossingLimit) {
  const char* name = "Example RPT 🔋🇵🇱";

  EXPECT_EQ(20u, mesh::validUtf8PrefixLength(name, 23));
}

TEST(UTF8Helpers, RejectsMalformedAndTruncatedSequences) {
  const char overlong[] = {'A', static_cast<char>(0xC0), static_cast<char>(0xAF), 0};
  const char surrogate[] = {'A', static_cast<char>(0xED), static_cast<char>(0xA0), static_cast<char>(0x80), 0};
  const char out_of_range[] = {'A', static_cast<char>(0xF4), static_cast<char>(0x90), static_cast<char>(0x80), static_cast<char>(0x80), 0};
  const char truncated[] = {'A', static_cast<char>(0xF0), static_cast<char>(0x9F), 0};

  EXPECT_EQ(1u, mesh::validUtf8PrefixLength(overlong, sizeof(overlong)));
  EXPECT_EQ(1u, mesh::validUtf8PrefixLength(surrogate, sizeof(surrogate)));
  EXPECT_EQ(1u, mesh::validUtf8PrefixLength(out_of_range, sizeof(out_of_range)));
  EXPECT_EQ(1u, mesh::validUtf8PrefixLength(truncated, sizeof(truncated)));
}

TEST(UTF8Helpers, RejectsUnexpectedContinuationByte) {
  const char invalid[] = {'A', static_cast<char>(0x80), 'B', 0};

  EXPECT_EQ(1u, mesh::validUtf8PrefixLength(invalid, sizeof(invalid)));
}

TEST(UTF8Helpers, TransliteratesPolishDiacritics) {
  char display_text[96];

  mesh::transliterateUtf8ForDisplay(
      display_text, "Zażółć gęślą jaźń / ZAŻÓŁĆ GĘŚLĄ JAŹŃ", sizeof(display_text));

  EXPECT_STREQ("Zazolc gesla jazn / ZAZOLC GESLA JAZN", display_text);
}

TEST(UTF8Helpers, TransliteratesCommonLatinDiacritics) {
  char display_text[64];

  mesh::transliterateUtf8ForDisplay(display_text, "Český déjà vu", sizeof(display_text));

  EXPECT_STREQ("Cesky deja vu", display_text);
}

TEST(UTF8Helpers, RemovesCombiningDiacritics) {
  char display_text[16];

  mesh::transliterateUtf8ForDisplay(display_text, "Cafe\u0301", sizeof(display_text));

  EXPECT_STREQ("Cafe", display_text);
}

TEST(UTF8Helpers, UsesOneBlockPerUnsupportedCodePoint) {
  char display_text[16];
  const char expected[] = {
      static_cast<char>(0xDB), static_cast<char>(0xDB), static_cast<char>(0xDB), 0};

  mesh::transliterateUtf8ForDisplay(display_text, "🔋🇵🇱", sizeof(display_text));

  EXPECT_STREQ(expected, display_text);
}

TEST(UTF8Helpers, HandlesEmptyDestinationAndNullSource) {
  char display_text[] = "unchanged";
  char empty_source_result[2] = {'X', 0};

  EXPECT_EQ(0u, mesh::transliterateUtf8ForDisplay(display_text, "ą", 0));
  EXPECT_STREQ("unchanged", display_text);
  EXPECT_EQ(0u, mesh::transliterateUtf8ForDisplay(empty_source_result, nullptr, sizeof(empty_source_result)));
  EXPECT_STREQ("", empty_source_result);
}

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
