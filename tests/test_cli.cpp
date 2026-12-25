#include <catch2/matchers/catch_matchers_exception.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "cli/args.hpp"
#include "cli/input.hpp"
#include "helpers.hpp"

using namespace susp;
using Catch::Matchers::MessageMatches;
using Catch::Matchers::ContainsSubstring;

TEST_CASE("command-line options are parsed") {
  const Args a({"car.yaml", "--speed", "15", "--travel=-80:60", "--view", "road.yaml"},
               {"speed", "travel"}, {"view"});
  CHECK(a.positional() == std::vector<std::string>{"car.yaml", "road.yaml"});
  CHECK(a.number("speed") == 15.0);
  CHECK(a.range("travel") == std::pair(-80.0, 60.0));
  CHECK(a.flag("view"));

  const Args negative({"--travel", "-80:80"}, {"travel"}, {});
  CHECK(negative.range("travel") == std::pair(-80.0, 80.0));
}

TEST_CASE("mistakes on the command line are explained") {
  const std::vector<std::string> options{"speed", "travel"}, flags{"view"};
  CHECK_THROWS_MATCHES(Args({"--sped", "3"}, options, flags), UsageError,
                       MessageMatches(ContainsSubstring("did you mean 'speed'?")));
  CHECK_THROWS_AS(Args({"--speed"}, options, flags), UsageError);
  CHECK_THROWS_AS(Args({"--view=yes"}, options, flags), UsageError);
  CHECK_THROWS_AS(Args({"--speed", "fast"}, options, flags).number("speed"), UsageError);
  CHECK_THROWS_AS(Args({"--travel", "80"}, options, flags).range("travel"), UsageError);
  CHECK_THROWS_AS(Args({"--travel", "80:-80"}, options, flags).range("travel"), UsageError);
}

TEST_CASE("built-in templates can be named like files") {
  Diagnostics diag;
  const auto doc = openInput("macpherson", "", diag);
  REQUIRE(doc);
  CHECK(detectKind(*doc) == "suspension");
  CHECK_FALSE(openInput("macphersen", "", diag));
  CHECK_THAT(diag.toString(), ContainsSubstring("did you mean 'macpherson'?"));
}
