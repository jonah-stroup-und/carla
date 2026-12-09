// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerConsoleDefaults.h"
#include "Carla.h"

#include <util/ue-header-guard-begin.h>
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaServerConsoleDefaults, Log, All);

namespace
{
  /// Where console values are saved: Config/DefaultEngine.ini (read by
  /// Unreal at startup), or with -server-observe Config/ObserveDefaults.ini,
  /// which only the test mode reads (ApplyObserveDefaults), so changes made
  /// while testing never become the driving defaults.
  FString DefaultsPath;

  /// Sets Name=Value in the [ConsoleVariables] section of DefaultsPath,
  /// editing the text in place so its comments and other sections stay as
  /// they are (Unreal's config writer would rewrite the whole file).
  void WriteDefault(const FString &Name, const FString &Value)
  {
    const FString &Path = DefaultsPath;
    FString Text;
    if (!FFileHelper::LoadFileToString(Text, *Path))
    {
      UE_LOG(LogCarlaServerConsoleDefaults, Warning, TEXT("Console defaults: could not read %s"), *Path);
      return;
    }
    const bool bCrlf = Text.Contains(TEXT("\r\n"));
    TArray<FString> Lines;
    Text.Replace(TEXT("\r\n"), TEXT("\n")).ParseIntoArray(Lines, TEXT("\n"), false);
    if (Lines.Num() > 0 && Lines.Last().IsEmpty())
    {
      Lines.Pop(); // the file's final line break
    }

    const FString Entry = Name + TEXT("=") + Value;
    int32 Section = INDEX_NONE;
    for (int32 Index = 0; Index < Lines.Num(); ++Index)
    {
      if (Lines[Index].TrimStartAndEnd().Equals(TEXT("[ConsoleVariables]"), ESearchCase::IgnoreCase))
      {
        Section = Index;
        break;
      }
    }
    if (Section == INDEX_NONE)
    {
      Lines.Add(TEXT(""));
      Lines.Add(TEXT("[ConsoleVariables]"));
      Lines.Add(Entry);
    }
    else
    {
      int32 End = Section + 1;
      int32 LastEntry = Section;
      bool bReplaced = false;
      for (; End < Lines.Num(); ++End)
      {
        const FString Line = Lines[End].TrimStartAndEnd();
        if (Line.StartsWith(TEXT("[")))
        {
          break;
        }
        if (!Line.IsEmpty())
        {
          LastEntry = End;
        }
        FString Key, Rest;
        if (!Line.StartsWith(TEXT(";")) && Line.Split(TEXT("="), &Key, &Rest) &&
            Key.TrimStartAndEnd().Equals(Name, ESearchCase::IgnoreCase))
        {
          Lines[End] = Entry;
          bReplaced = true;
        }
      }
      if (!bReplaced)
      {
        Lines.Insert(Entry, LastEntry + 1);
      }
    }

    const FString Joined = FString::Join(Lines, bCrlf ? TEXT("\r\n") : TEXT("\n")) + (bCrlf ? TEXT("\r\n") : TEXT("\n"));
    if (FFileHelper::SaveStringToFile(Joined, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
    {
      UE_LOG(LogCarlaServerConsoleDefaults, Log, TEXT("Console defaults: %s saved to %s"), *Entry, *Path);
    }
    else
    {
      UE_LOG(LogCarlaServerConsoleDefaults, Warning, TEXT("Console defaults: could not write %s"), *Path);
    }
  }
}

/// -server-observe: the values saved in Config/ObserveDefaults.ini, applied
/// over DefaultEngine.ini's (as if typed in the console, so they also count
/// as set for carla.TrafficCars and carla.WalkerCount).
static void ApplyObserveDefaults()
{
  FString Text;
  if (!FFileHelper::LoadFileToString(Text, *DefaultsPath))
  {
    FFileHelper::SaveStringToFile(
        TEXT("; Console values for the -server-observe test mode: set in its console, saved here, applied over\n")
        TEXT("; DefaultEngine.ini only in that mode (the driving mode never reads this file).\n")
        TEXT("[ConsoleVariables]\n"),
        *DefaultsPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    return;
  }
  TArray<FString> Lines;
  Text.Replace(TEXT("\r\n"), TEXT("\n")).ParseIntoArray(Lines, TEXT("\n"), true);
  bool bInSection = false;
  int32 Applied = 0;
  for (const FString &Raw : Lines)
  {
    const FString Line = Raw.TrimStartAndEnd();
    if (Line.StartsWith(TEXT("[")))
    {
      bInSection = Line.Equals(TEXT("[ConsoleVariables]"), ESearchCase::IgnoreCase);
      continue;
    }
    FString Key, Value;
    if (!bInSection || Line.StartsWith(TEXT(";")) || !Line.Split(TEXT("="), &Key, &Value))
    {
      continue;
    }
    if (IConsoleVariable *Variable = IConsoleManager::Get().FindConsoleVariable(*Key.TrimStartAndEnd()))
    {
      Variable->Set(*Value.TrimStartAndEnd(), ECVF_SetByConsole);
      ++Applied;
    }
  }
  UE_LOG(LogCarlaServerConsoleDefaults, Log, TEXT("Console defaults: test mode, %d values from %s"), Applied, *DefaultsPath);
}

void FServerConsoleDefaults::Install()
{
  static bool bInstalled = false;
  if (bInstalled)
  {
    return;
  }
  bInstalled = true;
  const bool bObserve = FParse::Param(FCommandLine::Get(), TEXT("server-observe"));
  DefaultsPath = FPaths::ConvertRelativePathToFull(
      FPaths::ProjectConfigDir() / (bObserve ? TEXT("ObserveDefaults.ini") : TEXT("DefaultEngine.ini")));
  if (bObserve)
  {
    ApplyObserveDefaults(); // before the hooks: applying them is not a change to save
  }
  int32 Hooked = 0;
  IConsoleManager::Get().ForEachConsoleObjectThatStartsWith(
      FConsoleObjectVisitor::CreateLambda([&Hooked](const TCHAR *Name, IConsoleObject *Object)
      {
        IConsoleVariable *Variable = Object != nullptr ? Object->AsVariable() : nullptr;
        if (Variable == nullptr)
        {
          return;
        }
        const FString VariableName(Name);
        Variable->OnChangedDelegate().AddLambda([VariableName](IConsoleVariable *Changed)
        {
          if ((Changed->GetFlags() & ECVF_SetByMask) == ECVF_SetByConsole)
          {
            WriteDefault(VariableName, Changed->GetString());
          }
        });
        ++Hooked;
      }),
      TEXT("carla."));
  UE_LOG(LogCarlaServerConsoleDefaults, Log,
      TEXT("Console defaults: %d carla.* console variables save to %s when set in the console"), Hooked, *DefaultsPath);
}
